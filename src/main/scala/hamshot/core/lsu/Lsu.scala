package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass
import hamshot.isa.TrapCause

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

/** Narrow execution snapshot handed from the issue stage to the LSU. */
class LsuReq extends Bundle {
  val pc        = UInt(32.W)
  val len       = UInt(3.W)
  val src1Val   = UInt(32.W)
  val src2Val   = UInt(32.W)
  val fpSrc2Val = UInt(32.W)
  val imm       = UInt(32.W)
  val funct3    = UInt(3.W)
  val opClass   = OpClass()
  val useFpRs2  = Bool()
}

class LoadQueueEntry(implicit p: HamshotParameter) extends Bundle {
  val idx     = UInt(RobConfig.IdxWidth.W)
  val addr    = UInt(32.W)
  val eff     = UInt(32.W)
  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)
  val nextPc  = UInt(32.W)
  val funct3  = UInt(3.W)
}

class LsuIO(implicit p: HamshotParameter) extends Bundle {
  val dmem = new DataPort

  // Accepted store lanes reserve ROB tags tail and tail+1 respectively.
  // storeSpace is the free count before allocations or retirement this cycle.
  val allocStore = Input(Vec(2, Bool()))
  val storeSpace = Output(UInt(3.W))
  val tail       = Input(UInt(RobConfig.IdxWidth.W))
  val head       = Input(UInt(RobConfig.IdxWidth.W))
  val headStore  = Output(new HeadStoreView)

  val reqValid = Input(Bool())
  val reqIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val reqEntry = Input(new LsuReq)

  val trapValid      = Input(Bool())
  val branchFlush    = Input(Bool())
  val branchFlushIdx = Input(UInt(RobConfig.IdxWidth.W))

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
  * store queue and forwarding, data-port state machine and load response
  * assembly. It returns a single slot completion for memory operations.
  */
class Lsu(implicit p: HamshotParameter) extends Module {
  val io = IO(new LsuIO)

  val memIdle    = 0.U(3.W)
  val memLoadReq = 1.U(3.W)
  val memLoadRsp = 2.U(3.W)
  val memStoReq  = 3.U(3.W)
  val memStoRsp  = 4.U(3.W)
  val memDrain   = 5.U(3.W)
  val memState   = RegInit(memIdle)
  val memIdx     = RegInit(0.U(RobConfig.IdxWidth.W))
  val memEffAddr = RegInit(0.U(32.W))
  val memNextPc  = RegInit(0.U(32.W))
  val memFunct3  = RegInit(0.U(3.W))
  val reqAddrReg = RegInit(0.U(32.W))
  val memFwdData = RegInit(0.U(32.W))
  val memFwdMask = RegInit(0.U(4.W))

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

  val sq = Module(new StoreQueue)
  sq.io.allocStore        := io.allocStore
  sq.io.head              := io.head
  sq.io.tail              := io.tail
  sq.io.trapValid         := io.trapValid
  sq.io.branchFlush.valid := io.branchFlush
  sq.io.branchFlush.bits  := io.branchFlushIdx
  sq.io.reqIdx            := io.reqIdx
  io.storeSpace           := sq.io.storeSpace
  io.headStore            := sq.io.headStore
  val headStoreReady = RegInit(false.B)

  val effAddr  = e0.src1Val + e0.imm
  val wordAddr = Cat(effAddr(31, 2), 0.U(2.W))
  // Loads and stores share lane selection; funct3(2) only controls extension.
  val aligned  = WireDefault(true.B)
  val byteMask = WireDefault("b1111".U(4.W))
  switch(e0.funct3(1, 0)) {
    is("b00".U)(byteMask := ("b0001".U(4.W) << effAddr(1, 0)))
    is("b01".U) {
      aligned  := effAddr(0) === 0.U
      byteMask := ("b0011".U(4.W) << effAddr(1, 0))
    }
    is("b10".U)(aligned := effAddr(1, 0) === 0.U)
  }
  val storeDataRaw =
    if (p.ExtF) Mux(e0.useFpRs2, e0.fpSrc2Val, e0.src2Val)
    else e0.src2Val
  val storeDataShifted = storeDataRaw << Cat(effAddr(1, 0), 0.U(3.W))
  val storeData        = storeDataShifted(31, 0)

  sq.io.wordAddr := wordAddr
  val fwdData = sq.io.fwdData
  val fwdMask = sq.io.fwdMask

  // A paired redirect squashes only a younger execution lane.
  val squashed = io.branchFlush &&
    (io.reqIdx - io.head) > (io.branchFlushIdx - io.head)
  val reqValid       = io.reqValid && !squashed
  val isLoad         = e0.opClass === OpClass.load
  val isStore        = e0.opClass === OpClass.store
  val loadStart      = reqValid && isLoad && aligned
  val loadMisal      = reqValid && isLoad && !aligned
  val loadFwdCovered = (fwdMask & byteMask) === byteMask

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
  val storeExecStart  = reqValid && isStore && aligned
  val storeMisal      = reqValid && isStore && !aligned
  sq.io.write.valid     := storeExecStart
  sq.io.write.bits.data := storeData
  sq.io.write.bits.strb := byteMask

  val loadRespTake =
    memState === memLoadRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRespHandshake =
    memState === memStoRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRetire =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  sq.io.retire   := storeRetire
  headStoreReady := io.headStore.ready && !storeRetire && !io.trapValid

  val storeCommitStart =
    headStoreReady && memState === memIdle && !io.trapValid && !io.branchFlush

  val respDone = io.dmem.resp.valid && !io.branchFlush
  val qHead    = lqEntries(lqHead)

  val idleQueuedLoadReq = memState === memIdle && !storeCommitStart &&
    !lqEmpty && !io.trapValid
  val idleDirectLoadReq = memState === memIdle && !storeCommitStart &&
    lqEmpty && !io.trapValid && loadMissStart
  val directLoadAddr = Mux(idleQueuedLoadReq, qHead.addr, wordAddr)

  val lqPush           = loadMissStart && !idleDirectLoadReq && !io.trapValid
  val lqPop            = idleQueuedLoadReq
  val loadCompleteNext = idleDirectLoadReq && io.dmem.req.ready

  val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx     := io.reqIdx
  lqPushEntry.addr    := wordAddr
  lqPushEntry.eff     := effAddr
  lqPushEntry.fwdData := fwdData
  lqPushEntry.fwdMask := fwdMask
  lqPushEntry.nextPc  := e0.pc + e0.len
  lqPushEntry.funct3  := e0.funct3

  val comp = WireDefault(0.U.asTypeOf(new Completion))
  val sync = WireDefault(0.U.asTypeOf(new LsuSync))

  when(loadMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.LoadAddressMisaligned.U
    sync.tval  := effAddr
  }
  when(storeMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.StoreAddressMisaligned.U
    sync.tval  := effAddr
  }
  when(storeExecStart) {
    sync.valid  := true.B
    sync.nextPc := e0.pc + e0.len
    sync.store  := true.B
    sync.stAddr := wordAddr
    sync.stData := storeData
    sync.stStrb := byteMask
    sync.stEff  := effAddr
  }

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
  val respLoaded = extractLoad(respMerged, memEffAddr, memFunct3)

  when(loadRespTake) {
    comp.valid  := true.B
    comp.idx    := memIdx
    comp.nextPc := memNextPc
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := TrapCause.LoadAccessFault.U
      comp.tval  := memEffAddr
    }.otherwise {
      comp.result := respLoaded
    }
  }

  val bypassValue =
    extractLoad(fwdData, effAddr, e0.funct3)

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

  // The SQ head remains stable through request backpressure and response.
  val storeReq = storeCommitStart || memState === memStoReq
  val loadReq  = idleQueuedLoadReq || idleDirectLoadReq ||
    memState === memLoadReq
  io.dmem.req.valid      := storeReq || loadReq
  io.dmem.req.bits.write := storeReq
  io.dmem.req.bits.addr  := Mux(
    storeReq,
    io.headStore.targetAddr,
    Mux(memState === memLoadReq, reqAddrReg, directLoadAddr),
  )
  io.dmem.req.bits.wdata := Mux(storeReq, io.headStore.result, 0.U)
  io.dmem.req.bits.wstrb := Mux(storeReq, io.headStore.stStrb, 0.U)
  io.dmem.resp.ready     := memState === memDrain ||
    ((memState === memLoadRsp || memState === memStoRsp) && !io.branchFlush)

  val nextMemState = WireDefault(memState)
  // Responses are untagged. A killed load, even one accepted on the trap
  // edge, must drain before a new load or head store can use the port.
  when(memState === memDrain) {
    when(io.dmem.resp.fire) {
      nextMemState := memIdle
    }
  }.elsewhen(io.trapValid) {
    val pendingLoad = (memState === memLoadReq && io.dmem.req.fire) ||
      (memState === memLoadRsp && !io.dmem.resp.fire)
    nextMemState := Mux(pendingLoad, memDrain, memIdle)
  }.otherwise {
    when(memState === memIdle) {
      when(storeCommitStart) {
        memIdx       := io.head
        nextMemState := Mux(io.dmem.req.ready, memStoRsp, memStoReq)
      }.elsewhen(!lqEmpty) {
        memIdx       := qHead.idx
        memEffAddr   := qHead.eff
        memNextPc    := qHead.nextPc
        memFunct3    := qHead.funct3
        reqAddrReg   := qHead.addr
        memFwdData   := qHead.fwdData
        memFwdMask   := qHead.fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }.elsewhen(loadMissStart) {
        memIdx       := io.reqIdx
        memEffAddr   := effAddr
        memNextPc    := e0.pc + e0.len
        memFunct3    := e0.funct3
        reqAddrReg   := wordAddr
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
  memState := nextMemState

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
