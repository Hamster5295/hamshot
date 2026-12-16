package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.isa.OpClass
import hamshot.isa.TrapCause
import hamshot.utils.CoreUtils.wrapAdd

class LsuIO(implicit p: HamshotParameter) extends Bundle {
  val dmem = new DataPort

  val robEntries = Input(Vec(RobConfig.Depth, new RobEntry))
  val head       = Input(UInt(4.W))

  val reqValid = Input(Bool())
  val reqIdx   = Input(UInt(4.W))

  val trapValid   = Input(Bool())
  val branchFlush = Input(Bool())

  val comp = Output(new Completion)

  val startValid   = Output(Bool())
  val startIdx     = Output(UInt(4.W))
  val startFwdData = Output(UInt(32.W))
  val startFwdMask = Output(UInt(4.W))

  val memIdle            = Output(Bool())
  val memBusy            = Output(Bool())
  val loadRespTake       = Output(Bool())
  val storeRespHandshake = Output(Bool())
  val storeRetire        = Output(Bool())
  val storeFault         = Output(Bool())
  val storeIdx           = Output(UInt(4.W))
}

/**
  * Load/store unit: address and alignment checks, store data formatting,
  * store-to-load forwarding scan, data-port state machine and load response
  * assembly. It returns a single slot completion for memory operations.
  */
class Lsu(implicit p: HamshotParameter) extends Module {
  val io = IO(new LsuIO)

  val memIdle    = 0.U(3.W)
  val memLoadReq = 1.U(3.W)
  val memLoadRsp = 2.U(3.W)
  val memStoReq  = 3.U(3.W)
  val memStoRsp  = 4.U(3.W)
  val memState   = RegInit(memIdle)
  val memIdx     = RegInit(0.U(4.W))
  val memEffAddr = RegInit(0.U(32.W))
  val reqAddrReg = RegInit(0.U(32.W))
  val reqDataReg = RegInit(0.U(32.W))
  val reqStrbReg = RegInit(0.U(4.W))

  val e0 = io.robEntries(io.reqIdx)

  val headEntry      = io.robEntries(io.head)
  val headStoreReady = headEntry.valid && headEntry.done && !headEntry.exc &&
    headEntry.info.opClass === OpClass.store

  val loadAddr    = e0.src1Val + e0.info.imm
  val loadAligned = WireDefault(true.B)
  switch(e0.info.funct3) {
    is("b001".U)(loadAligned := loadAddr(0) === 0.U)
    is("b101".U)(loadAligned := loadAddr(0) === 0.U)
    is("b010".U)(loadAligned := loadAddr(1, 0) === 0.U)
  }

  val storeAddr    = e0.src1Val + e0.info.imm
  val storeAligned = WireDefault(true.B)
  val storeStrb    = WireDefault("b0001".U(4.W))
  switch(e0.info.funct3) {
    is("b000".U)(storeStrb := ("b0001".U(4.W) << storeAddr(1, 0)))
    is("b001".U) {
      storeAligned := storeAddr(0) === 0.U
      storeStrb    := ("b0011".U(4.W) << storeAddr(1, 0))
    }
    is("b010".U) {
      storeAligned := storeAddr(1, 0) === 0.U
      storeStrb    := "b1111".U
    }
  }
  val storeDataRaw     = Mux(e0.info.useFpRs2, e0.fpSrc2Val, e0.src2Val)
  val storeDataShifted = storeDataRaw << Cat(storeAddr(1, 0), 0.U(3.W))
  val storeData        = storeDataShifted(31, 0)

  val loadWordAddr = Cat(loadAddr(31, 2), 0.U(2.W))
  val loadDist     = (io.reqIdx - io.head)(3, 0)
  val fwdBytes     = Wire(Vec(4, UInt(8.W)))
  val fwdBits      = Wire(Vec(4, Bool()))
  for (bi <- 0 until 4) {
    fwdBytes(bi) := 0.U
    fwdBits(bi)  := false.B
  }
  for (i <- 0 until RobConfig.Depth) {
    val idx   = wrapAdd(io.head, i.U(4.W), 4)
    val st    = io.robEntries(idx)
    val older = i.U(4.W) < loadDist && st.valid && st.done &&
      st.info.opClass === OpClass.store && st.stAddr === loadWordAddr
    for (bi <- 0 until 4) {
      when(older && st.stStrb(bi)) {
        fwdBits(bi)  := true.B
        fwdBytes(bi) := st.stData(8 * bi + 7, 8 * bi)
      }
    }
  }
  val fwdData = Cat(fwdBytes(3), fwdBytes(2), fwdBytes(1), fwdBytes(0))
  val fwdMask = Cat(fwdBits(3), fwdBits(2), fwdBits(1), fwdBits(0))

  val isLoad         = e0.info.opClass === OpClass.load
  val isStore        = e0.info.opClass === OpClass.store
  val loadStart      = io.reqValid && isLoad && loadAligned
  val loadMisal      = io.reqValid && isLoad && !loadAligned
  val storeExecStart = io.reqValid && isStore && storeAligned
  val storeMisal     = io.reqValid && isStore && !storeAligned

  val loadRespTake =
    memState === memLoadRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRespHandshake =
    memState === memStoRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRetire =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  val storeCommitStart =
    headStoreReady && memState === memIdle && !io.trapValid && !io.branchFlush

  val comp = WireDefault(0.U.asTypeOf(new Completion))

  when(loadMisal) {
    comp.valid := true.B
    comp.idx   := io.reqIdx
    comp.exc   := true.B
    comp.cause := TrapCause.LoadAddressMisaligned.U
    comp.tval  := loadAddr
  }
  when(storeMisal) {
    comp.valid := true.B
    comp.idx   := io.reqIdx
    comp.exc   := true.B
    comp.cause := TrapCause.StoreAddressMisaligned.U
    comp.tval  := storeAddr
  }
  when(storeExecStart) {
    comp.valid  := true.B
    comp.idx    := io.reqIdx
    comp.nextPc := e0.pc + e0.len
    comp.store  := true.B
    comp.stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    comp.stData := storeData
    comp.stStrb := storeStrb
    comp.stEff  := storeAddr
  }

  when(loadRespTake) {
    val reqEntry    = io.robEntries(memIdx)
    val mergedBytes = Wire(Vec(4, UInt(8.W)))
    for (bi <- 0 until 4) {
      mergedBytes(bi) := Mux(
        reqEntry.fwdMask(bi),
        reqEntry.fwdData(8 * bi + 7, 8 * bi),
        io.dmem.resp.bits.rdata(8 * bi + 7, 8 * bi),
      )
    }
    val merged =
      Cat(mergedBytes(3), mergedBytes(2), mergedBytes(1), mergedBytes(0))
    val shifted = merged >> Cat(memEffAddr(1, 0), 0.U(3.W))
    val loaded  = WireDefault(shifted)
    switch(reqEntry.info.funct3) {
      is("b000".U)(loaded := Cat(Fill(24, shifted(7)), shifted(7, 0)))
      is("b001".U)(loaded := Cat(Fill(16, shifted(15)), shifted(15, 0)))
      is("b010".U)(loaded := shifted)
      is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
      is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
    }
    comp.valid  := true.B
    comp.idx    := memIdx
    comp.nextPc := reqEntry.pc + reqEntry.len
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := TrapCause.LoadAccessFault.U
      comp.tval  := memEffAddr
    }.otherwise {
      comp.result := loaded
    }
  }

  io.comp         := comp
  io.startValid   := loadStart
  io.startIdx     := io.reqIdx
  io.startFwdData := Mux(loadStart, fwdData, 0.U)
  io.startFwdMask := Mux(loadStart, fwdMask, 0.U)

  io.memIdle            := memState === memIdle
  io.memBusy            := memState =/= memIdle
  io.loadRespTake       := loadRespTake
  io.storeRespHandshake := storeRespHandshake
  io.storeRetire        := storeRetire
  io.storeFault         := storeFault
  io.storeIdx           := memIdx

  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := false.B
  io.dmem.req.bits.addr  := 0.U
  io.dmem.req.bits.wdata := 0.U
  io.dmem.req.bits.wstrb := 0.U
  io.dmem.resp.ready     := false.B

  when(memState === memLoadReq) {
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := false.B
    io.dmem.req.bits.addr  := reqAddrReg
  }.elsewhen(memState === memLoadRsp) {
    io.dmem.resp.ready := !io.branchFlush
  }.elsewhen(memState === memStoReq) {
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := true.B
    io.dmem.req.bits.addr  := reqAddrReg
    io.dmem.req.bits.wdata := reqDataReg
    io.dmem.req.bits.wstrb := reqStrbReg
  }.elsewhen(memState === memStoRsp) {
    io.dmem.resp.ready := !io.branchFlush
  }

  when(io.trapValid) {
    memState := memIdle
  }.otherwise {
    when(memState === memIdle) {
      when(storeCommitStart) {
        memState := memStoReq
        memIdx   := io.head
        val st = io.robEntries(io.head)
        reqAddrReg := st.stAddr
        reqDataReg := st.stData
        reqStrbReg := st.stStrb
      }.elsewhen(loadStart) {
        memState   := memLoadReq
        memIdx     := io.reqIdx
        memEffAddr := loadAddr
        reqAddrReg := Cat(loadAddr(31, 2), 0.U(2.W))
      }
    }.elsewhen(memState === memLoadReq) {
      when(io.dmem.req.ready) {
        memState := memLoadRsp
      }
    }.elsewhen(memState === memLoadRsp) {
      when(io.dmem.resp.valid && !io.branchFlush) {
        memState := memIdle
      }
    }.elsewhen(memState === memStoReq) {
      when(io.dmem.req.ready) {
        memState := memStoRsp
      }
    }.elsewhen(memState === memStoRsp) {
      when(io.dmem.resp.valid && !io.branchFlush) {
        memState := memIdle
      }
    }
  }
}
