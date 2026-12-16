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

class LsuSync extends Bundle {
  val valid  = Bool()
  val exc    = Bool()
  val cause  = UInt(6.W)
  val tval   = UInt(32.W)
  val nextPc = UInt(32.W)
  val store  = Bool()
  val stAddr = UInt(32.W)
  val stData = UInt(32.W)
  val stStrb = UInt(4.W)
  val stEff  = UInt(32.W)
}

class LoadQueueEntry(implicit p: HamshotParameter) extends Bundle {
  val idx     = UInt(RobConfig.IdxWidth.W)
  val addr    = UInt(32.W)
  val eff     = UInt(32.W)
  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)
}

class LsuIO(implicit p: HamshotParameter) extends Bundle {
  val dmem = new DataPort

  val robEntries = Input(Vec(RobConfig.Depth, new RobEntry))
  val head       = Input(UInt(RobConfig.IdxWidth.W))

  val reqValid = Input(Bool())
  val reqIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val reqEntry = Input(new RobEntry)

  val trapValid   = Input(Bool())
  val branchFlush = Input(Bool())

  val comp       = Output(new Completion)
  val sync       = Output(new LsuSync)
  val bypassHit  = Output(Bool())
  val bypassData = Output(UInt(32.W))
  val lateValid  = Output(Bool())
  val lateIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val lateData   = Output(UInt(32.W))

  val startValid = Output(Bool())
  val startIdx   = Output(UInt(RobConfig.IdxWidth.W))

  val memIdle            = Output(Bool())
  val memBusy            = Output(Bool())
  val loadRespTake       = Output(Bool())
  val loadCompleteNext   = Output(Bool())
  val storeRespHandshake = Output(Bool())
  val storeRetire        = Output(Bool())
  val storeFault         = Output(Bool())
  val storeIdx           = Output(UInt(RobConfig.IdxWidth.W))
  val loadFull           = Output(Bool())
}

/**
  * Load/store unit: address and alignment checks, store data formatting,
  * store-to-load forwarding scan, data-port state machine and load response
  * assembly. It returns a single slot completion for memory operations.
  */
class Lsu(implicit p: HamshotParameter) extends Module {
  val io = IO(new LsuIO)

  val memIdle     = 0.U(3.W)
  val memLoadReq  = 1.U(3.W)
  val memLoadRsp  = 2.U(3.W)
  val memStoReq   = 3.U(3.W)
  val memStoRsp   = 4.U(3.W)
  val memState    = RegInit(memIdle)
  val memIdx      = RegInit(0.U(RobConfig.IdxWidth.W))
  val memEffAddr  = RegInit(0.U(32.W))
  val reqAddrReg  = RegInit(0.U(32.W))
  val reqDataReg  = RegInit(0.U(32.W))
  val reqStrbReg  = RegInit(0.U(4.W))
  val reqValidOut = RegInit(false.B)
  val reqWriteOut = RegInit(false.B)
  val memFwdData  = RegInit(0.U(32.W))
  val memFwdMask  = RegInit(0.U(4.W))

  val lqDepth   = 4
  val lqEntries = RegInit(
    VecInit(Seq.fill(lqDepth)(0.U.asTypeOf(new LoadQueueEntry))),
  )
  val lqHead  = RegInit(0.U(2.W))
  val lqTail  = RegInit(0.U(2.W))
  val lqCount = RegInit(0.U(3.W))
  val lqEmpty = lqCount === 0.U
  val lqFull  = lqCount === lqDepth.U

  val e0 = io.reqEntry

  val headEntry          = io.robEntries(io.head)
  val headStoreReadyComb = headEntry.valid && headEntry.done &&
    !headEntry.exc && headEntry.info.opClass === OpClass.store
  val headStoreReadyReg = RegInit(false.B)
  val headStoreReady    = headStoreReadyReg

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
  val storeDataRaw =
    if (p.ExtF) Mux(e0.info.useFpRs2, e0.fpSrc2Val, e0.src2Val)
    else e0.src2Val
  val storeDataShifted = storeDataRaw << Cat(storeAddr(1, 0), 0.U(3.W))
  val storeData        = storeDataShifted(31, 0)

  val loadWordAddr = Cat(loadAddr(31, 2), 0.U(2.W))
  val loadDist     = (io.reqIdx - io.head)(RobConfig.IdxWidth - 1, 0)
  val fwdBytes     = Wire(Vec(4, UInt(8.W)))
  val fwdBits      = Wire(Vec(4, Bool()))
  val laneSt       = Wire(Vec(RobConfig.Depth, new RobEntry))
  val laneOlder    = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    val idx = wrapAdd(io.head, i.U(RobConfig.IdxWidth.W), RobConfig.IdxWidth)
    val st  = io.robEntries(idx)
    laneSt(i)    := st
    laneOlder(i) := i.U(RobConfig.IdxWidth.W) < loadDist &&
      st.valid && st.done &&
      st.info.opClass === OpClass.store && st.targetAddr === loadWordAddr
  }
  for (bi <- 0 until 4) {
    val cand  = Wire(Vec(RobConfig.Depth, Bool()))
    var level = Wire(Vec(RobConfig.Depth, UInt(9.W)))
    for (i <- 0 until RobConfig.Depth) {
      val st = laneSt(i)
      cand(i)  := laneOlder(i) && st.stStrb(bi)
      level(i) := Cat(cand(i), st.result(8 * bi + 7, 8 * bi))
    }
    for (step <- 0 until log2Ceil(RobConfig.Depth)) {
      val width = RobConfig.Depth >> (step + 1)
      val next  = Wire(Vec(width, UInt(9.W)))
      for (k <- 0 until width) {
        next(k) := Mux(level(2 * k + 1)(8), level(2 * k + 1), level(2 * k))
      }
      level = next
    }
    fwdBits(bi)  := level(0)(8)
    fwdBytes(bi) := level(0)(7, 0)
  }
  val fwdData = Cat(fwdBytes(3), fwdBytes(2), fwdBytes(1), fwdBytes(0))
  val fwdMask = Cat(fwdBits(3), fwdBits(2), fwdBits(1), fwdBits(0))

  val isLoad    = e0.info.opClass === OpClass.load
  val isStore   = e0.info.opClass === OpClass.store
  val loadStart = io.reqValid && isLoad && loadAligned
  val loadMisal = io.reqValid && isLoad && !loadAligned

  val loadNeedMask = WireDefault("b1111".U(4.W))
  switch(e0.info.funct3) {
    is("b000".U)(loadNeedMask := ("b0001".U(4.W) << loadAddr(1, 0)))
    is("b001".U)(loadNeedMask := ("b0011".U(4.W) << loadAddr(1, 0)))
  }
  val loadFwdCovered = (fwdMask & loadNeedMask) === loadNeedMask

  def extractLoad(merged: UInt, eff: UInt, funct3: UInt): UInt = {
    val shifted = merged >> Cat(eff(1, 0), 0.U(3.W))
    val loaded  = WireDefault(shifted)
    switch(funct3) {
      is("b000".U)(loaded := Cat(Fill(24, shifted(7)), shifted(7, 0)))
      is("b001".U)(loaded := Cat(Fill(16, shifted(15)), shifted(15, 0)))
      is("b010".U)(loaded := shifted)
      is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
      is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
    }
    loaded
  }

  val loadBypassStart = loadStart && loadFwdCovered
  val loadMissStart   = loadStart && !loadFwdCovered
  val storeExecStart  = io.reqValid && isStore && storeAligned
  val storeMisal      = io.reqValid && isStore && !storeAligned

  val loadRespTake =
    memState === memLoadRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRespHandshake =
    memState === memStoRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRetire =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  headStoreReadyReg := headStoreReadyComb && !storeRetire && !io.trapValid

  val storeCommitStart =
    headStoreReady && memState === memIdle && !io.trapValid && !io.branchFlush

  val respDone = io.dmem.resp.valid && !io.branchFlush
  val qHead    = lqEntries(lqHead)

  val idleStoreReq      = memState === memIdle && storeCommitStart
  val idleQueuedLoadReq = memState === memIdle && !storeCommitStart &&
    !lqEmpty && !io.trapValid
  val idleDirectLoadReq = memState === memIdle && !storeCommitStart &&
    lqEmpty && !io.trapValid && loadMissStart
  val directReq =
    idleStoreReq || idleQueuedLoadReq || idleDirectLoadReq
  val directAddr = Mux(
    idleStoreReq,
    headEntry.targetAddr,
    Mux(idleQueuedLoadReq, qHead.addr, Cat(loadAddr(31, 2), 0.U(2.W))),
  )

  val lqPush           = loadMissStart && !idleDirectLoadReq && !io.trapValid
  val lqPop            = idleQueuedLoadReq
  val loadCompleteNext = idleDirectLoadReq && io.dmem.req.ready

  val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx     := io.reqIdx
  lqPushEntry.addr    := Cat(loadAddr(31, 2), 0.U(2.W))
  lqPushEntry.eff     := loadAddr
  lqPushEntry.fwdData := fwdData
  lqPushEntry.fwdMask := fwdMask

  val comp = WireDefault(0.U.asTypeOf(new Completion))
  val sync = WireDefault(0.U.asTypeOf(new LsuSync))

  when(loadMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.LoadAddressMisaligned.U
    sync.tval  := loadAddr
  }
  when(storeMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.StoreAddressMisaligned.U
    sync.tval  := storeAddr
  }
  when(storeExecStart) {
    sync.valid  := true.B
    sync.nextPc := e0.pc + e0.len
    sync.store  := true.B
    sync.stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    sync.stData := storeData
    sync.stStrb := storeStrb
    sync.stEff  := storeAddr
  }

  val respEntry = io.robEntries(memIdx)
  val respBytes = Wire(Vec(4, UInt(8.W)))
  for (bi <- 0 until 4) {
    respBytes(bi) := Mux(
      memFwdMask(bi),
      memFwdData(8 * bi + 7, 8 * bi),
      io.dmem.resp.bits.rdata(8 * bi + 7, 8 * bi),
    )
  }
  val respMerged =
    Cat(respBytes(3), respBytes(2), respBytes(1), respBytes(0))
  val respLoaded = extractLoad(respMerged, memEffAddr, respEntry.info.funct3)

  when(loadRespTake) {
    comp.valid  := true.B
    comp.idx    := memIdx
    comp.nextPc := respEntry.pc + respEntry.len
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := TrapCause.LoadAccessFault.U
      comp.tval  := memEffAddr
    }.otherwise {
      comp.result := respLoaded
    }
  }

  val bypassValue =
    extractLoad(fwdData, loadAddr, e0.info.funct3)

  io.comp       := comp
  io.sync       := sync
  io.bypassHit  := loadBypassStart
  io.bypassData := bypassValue
  io.lateValid  :=
    memState === memLoadRsp && io.dmem.resp.valid &&
      !io.dmem.resp.bits.fault
  io.lateIdx    := memIdx
  io.lateData   := respLoaded
  io.startValid := loadMissStart
  io.startIdx   := io.reqIdx

  io.memIdle            := memState === memIdle
  io.memBusy            := memState =/= memIdle
  io.loadRespTake       := loadRespTake
  io.loadCompleteNext   := loadCompleteNext
  io.storeRespHandshake := storeRespHandshake
  io.storeRetire        := storeRetire
  io.storeFault         := storeFault
  io.storeIdx           := memIdx
  io.loadFull           := lqFull

  io.dmem.req.valid      := reqValidOut || directReq
  io.dmem.req.bits.write :=
    Mux(directReq, idleStoreReq, reqWriteOut)
  io.dmem.req.bits.addr :=
    Mux(directReq, directAddr, reqAddrReg)
  io.dmem.req.bits.wdata :=
    Mux(directReq, headEntry.result, reqDataReg)
  io.dmem.req.bits.wstrb :=
    Mux(directReq, headEntry.stStrb, reqStrbReg)
  io.dmem.resp.ready := (memState === memLoadRsp || memState === memStoRsp) &&
    !io.branchFlush

  val nextMemState = WireDefault(memState)
  when(io.trapValid) {
    nextMemState := memIdle
  }.otherwise {
    when(memState === memIdle) {
      when(storeCommitStart) {
        memIdx       := io.head
        reqAddrReg   := headEntry.targetAddr
        reqDataReg   := headEntry.result
        reqStrbReg   := headEntry.stStrb
        nextMemState := Mux(io.dmem.req.ready, memStoRsp, memStoReq)
      }.elsewhen(!lqEmpty) {
        memIdx       := qHead.idx
        memEffAddr   := qHead.eff
        reqAddrReg   := qHead.addr
        memFwdData   := qHead.fwdData
        memFwdMask   := qHead.fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }.elsewhen(loadMissStart) {
        memIdx       := io.reqIdx
        memEffAddr   := loadAddr
        reqAddrReg   := Cat(loadAddr(31, 2), 0.U(2.W))
        memFwdData   := fwdData
        memFwdMask   := fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }
    }.elsewhen(memState === memLoadReq) {
      when(io.dmem.req.ready) {
        nextMemState := memLoadRsp
      }
    }.elsewhen(memState === memLoadRsp) {
      when(respDone) {
        nextMemState := memIdle
      }
    }.elsewhen(memState === memStoReq) {
      when(io.dmem.req.ready) {
        nextMemState := memStoRsp
      }
    }.elsewhen(memState === memStoRsp) {
      when(respDone) {
        nextMemState := memIdle
      }
    }
  }
  memState    := nextMemState
  reqValidOut := nextMemState === memLoadReq || nextMemState === memStoReq
  reqWriteOut := nextMemState === memStoReq

  when(io.trapValid) {
    lqHead  := 0.U
    lqTail  := 0.U
    lqCount := 0.U
  }.otherwise {
    when(lqPush) {
      lqEntries(lqTail) := lqPushEntry
      lqTail            := (lqTail + 1.U)(1, 0)
    }
    when(lqPop) {
      lqHead := (lqHead + 1.U)(1, 0)
    }
    lqCount := lqCount + lqPush.asUInt - lqPop.asUInt
  }
}
