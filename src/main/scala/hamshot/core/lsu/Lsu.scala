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
  val valid = Bool()
  val exc   = Bool()
  val cause = UInt(6.W)
  val tval  = UInt(32.W)
}

/** Registered address-generation snapshot handed from EX to the LSU. */
class LsuReq(implicit p: HamshotParameter) extends Bundle {
  val effAddr      = UInt(32.W)
  val storeDataRaw = UInt(32.W)
  val funct3       = UInt(3.W)
  val load         = Bool()
  val store        = Bool()
  val pd           = UInt(p.PhysWidth.W)
}

class LoadQueueEntry(implicit p: HamshotParameter) extends Bundle {
  val idx     = UInt(RobConfig.IdxWidth.W)
  val eff     = UInt(32.W)
  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)
  val funct3  = UInt(3.W)
  val pd      = UInt(p.PhysWidth.W)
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

  // Direct EX-cycle load request for the idle-port fast path.
  val fastValid = Input(Bool())
  val fastIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val fastEntry = Input(new LsuReq)

  val trapValid      = Input(Bool())
  val branchFlush    = Input(Bool())
  val branchFlushIdx = Input(UInt(RobConfig.IdxWidth.W))

  val comp       = Output(new Completion)
  val sync       = Output(new LsuSync)
  val bypassHit  = Output(Bool())
  val bypassData = Output(UInt(32.W))
  val bypassEff  = Output(UInt(32.W))
  val bypassFunc = Output(UInt(3.W))
  val lateValid  = Output(Bool())

  val memBusy            = Output(Bool())
  val storeRespHandshake = Output(Bool())
  val storeRetire        = Output(Bool())
  val storeFault         = Output(Bool())
  val storeFaultPage     = Output(Bool())
  val loadFull           = Output(Bool())
  val idle               = Output(Bool())
}

/**
  * Load/store unit: address and alignment checks, store data formatting,
  * store queue and forwarding, data-port state machine and load response
  * assembly. It returns a single slot completion for memory operations.
  */
class Lsu(implicit p: HamshotParameter) extends LsuBase {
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
  val memFunct3  = RegInit(0.U(3.W))
  val memPd      = RegInit(0.U(p.PhysWidth.W))
  val reqAddrReg = RegInit(0.U(32.W))
  val memFwdData = RegInit(0.U(32.W))
  val memFwdMask = RegInit(0.U(4.W))
  val fastDup    = RegInit(false.B)

  val lqDepth   = 8
  val lqPtrW    = log2Ceil(lqDepth)
  val lqCountW  = log2Ceil(lqDepth + 1)
  val lqEntries = Mem(lqDepth, new LoadQueueEntry)
  val lqHead    = RegInit(0.U(lqPtrW.W))
  val lqTail    = RegInit(0.U(lqPtrW.W))
  val lqCount   = RegInit(0.U(lqCountW.W))
  val lqEmpty   = lqCount === 0.U
  val lqFull    = lqCount === lqDepth.U
  val lqIdx     = Reg(Vec(lqDepth, UInt(RobConfig.IdxWidth.W)))
  val lqKilled  = RegInit(VecInit(Seq.fill(lqDepth)(false.B)))
  val memKilled = RegInit(false.B)
  val branchAge = io.branchFlushIdx - io.head

  val e0 = io.reqEntry

  val sq = Module(new StoreQueue)
  LsuUtils.connectStoreQueue(sq, io)

  val effAddr  = e0.effAddr
  val wordAddr = Cat(effAddr(31, 2), 0.U(2.W))
  // Loads and stores share lane selection; funct3(2) only controls extension.
  val (aligned, byteMask) = LsuUtils.alignInfo(e0.funct3, effAddr)
  // Direct EX-cycle load fast path alignment and word address.
  val fastEffAddr = io.fastEntry.effAddr
  val fastWord    = Cat(fastEffAddr(31, 2), 0.U(2.W))
  val fastAligned = LsuUtils.isAligned(io.fastEntry.funct3, fastEffAddr)

  val storeData = LsuUtils.storeData(e0.storeDataRaw, effAddr)

  sq.io.wordAddr := wordAddr
  val fwdData = sq.io.fwdData
  val fwdMask = sq.io.fwdMask

  // The EX-cycle fast load is replayed by the AGU stage only to provide its
  // store-forwarding snapshot to the response path, so suppress duplicate
  // queue/bypass/memory side effects on that replay cycle.
  val aguIsFast = fastDup && io.reqValid && io.reqEntry.load
  // Loads may pass unresolved control flow; a redirect marks younger
  // queued or in-flight loads killed and suppresses their completion.
  val reqValid = io.reqValid && !aguIsFast
  if (p.Sim) when(io.branchFlush && reqValid) {
    assert((io.reqIdx - io.head) < (io.branchFlushIdx - io.head))
  }
  val isLoad         = e0.load
  val isStore        = e0.store
  val loadStart      = reqValid && isLoad && aligned
  val loadMisal      = reqValid && isLoad && !aligned
  val loadFwdCovered = (fwdMask & byteMask) === byteMask

  val loadBypassStart = loadStart && loadFwdCovered
  val loadMissStart   = loadStart && !loadFwdCovered
  val storeExecStart  = reqValid && isStore && aligned
  val storeMisal      = reqValid && isStore && !aligned
  sq.io.write.valid     := storeExecStart
  sq.io.write.bits.data := storeData
  sq.io.write.bits.strb := byteMask

  val loadRespTake =
    memState === memLoadRsp && io.dmem.resp.valid && !memKilled
  val storeRespHandshake =
    memState === memStoRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRetire =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  sq.io.retire := storeRetire

  // Register the match. This lets a queued load use the port on the first
  // cycle a store reaches the head and keeps ROB arbitration off the bus.
  val headStoreReady =
    RegNext(io.headStore.ready && !storeRetire && !io.trapValid, false.B)
  val storeCommitStart =
    headStoreReady && memState === memIdle && !io.trapValid &&
      !io.branchFlush

  val fastStart = io.fastValid && io.fastEntry.load && fastAligned &&
    memState === memIdle && !storeCommitStart && lqEmpty &&
    !io.trapValid && !io.branchFlush &&
    !(io.reqValid && io.reqEntry.load) &&
    !(io.reqValid && io.reqEntry.store && !aligned)

  val respDone    = io.dmem.resp.fire
  val qHead       = lqEntries(lqHead)
  val lqSkipValid = RegInit(false.B)
  val lqSkipSlot  = RegInit(0.U(lqPtrW.W))
  val lqSkipHead  = lqSkipValid && lqSkipSlot === lqHead
  val qHeadKilled = !lqEmpty &&
    (lqKilled(lqHead) || lqSkipHead ||
      (io.branchFlush && LsuUtils.youngerThan(qHead.idx, io.head, branchAge)))
  val lqDropHead = !lqEmpty && !io.trapValid && qHeadKilled

  val idleQueuedLoadReq = memState === memIdle && !storeCommitStart &&
    !lqEmpty && !io.trapValid && !qHeadKilled
  val idleDirectLoadReq = memState === memIdle && !storeCommitStart &&
    lqEmpty && !io.trapValid && loadMissStart
  val directLoadAddr =
    Mux(idleQueuedLoadReq, Cat(qHead.eff(31, 2), 0.U(2.W)), wordAddr)

  // Every aligned load reserves a tail entry. Direct and store-forwarded
  // loads complete through the fast paths and mark the reserved entry skipped
  // one cycle later, keeping the push enables off the forwarding path.
  val lqPush            = loadStart && !io.trapValid
  val lqPop             = idleQueuedLoadReq || lqDropHead
  val lqWriteTail       = loadStart
  val captureActiveLoad = memState === memIdle && !storeCommitStart &&
    !io.trapValid && lqEmpty && loadStart
  val lqSkipPush = loadStart && (loadBypassStart || idleDirectLoadReq)

  val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx     := io.reqIdx
  lqPushEntry.eff     := effAddr
  lqPushEntry.fwdData := fwdData
  lqPushEntry.fwdMask := fwdMask
  lqPushEntry.funct3  := e0.funct3
  lqPushEntry.pd      := e0.pd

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
    sync.valid := true.B
  }

  val respFwdData = Mux(fastDup, fwdData, memFwdData)
  val respFwdMask = Mux(fastDup, fwdMask, memFwdMask)
  val respMerged  =
    LsuUtils.mergeResponse(io.dmem.resp.bits.rdata, respFwdData, respFwdMask)
  val respLoaded = LsuUtils.extractLoad(respMerged, memEffAddr, memFunct3)

  comp.idx := memIdx
  comp.pd  := memPd
  when(loadRespTake) {
    comp.valid := true.B
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := Mux(
        io.dmem.resp.bits.pageFault,
        TrapCause.LoadPageFault.U,
        TrapCause.LoadAccessFault.U,
      )
      comp.tval := memEffAddr
    }.otherwise {
      comp.result := respLoaded
    }
  }

  io.comp       := comp
  io.sync       := sync
  io.bypassHit  := loadBypassStart
  io.bypassData := fwdData
  io.bypassEff  := effAddr
  io.bypassFunc := e0.funct3
  io.lateValid  :=
    memState === memLoadRsp && io.dmem.resp.valid &&
      !io.dmem.resp.bits.fault && !memKilled

  io.memBusy            := memState =/= memIdle
  io.storeRespHandshake := storeRespHandshake
  io.storeRetire        := storeRetire
  io.storeFault         := storeFault
  io.storeFaultPage     := storeFault && io.dmem.resp.bits.pageFault
  io.loadFull           := lqFull
  io.idle               := memState === memIdle && lqEmpty && !lqSkipValid

  // The SQ head remains stable through request backpressure and response.
  val storeReq = storeCommitStart || memState === memStoReq
  val loadReq  = idleQueuedLoadReq || idleDirectLoadReq ||
    memState === memLoadReq || fastStart
  io.dmem.req.valid      := storeReq || loadReq
  io.dmem.req.bits.write := storeReq
  io.dmem.req.bits.addr  := Mux(
    storeReq,
    io.headStore.targetAddr,
    Mux(
      memState === memLoadReq,
      reqAddrReg,
      Mux(fastStart, fastWord, directLoadAddr),
    ),
  )
  io.dmem.req.bits.wdata     := Mux(storeReq, io.headStore.result, 0.U)
  io.dmem.req.bits.wstrb     := Mux(storeReq, io.headStore.stStrb, 0.U)
  io.dmem.req.bits.atomic    := false.B
  io.dmem.req.bits.atomicOp  := 0.U
  io.dmem.req.bits.atomicSrc := 0.U
  io.dmem.resp.ready         := memState === memDrain ||
    memState === memLoadRsp || (memState === memStoRsp && !io.branchFlush)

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
      }.elsewhen(idleQueuedLoadReq) {
        memIdx       := qHead.idx
        memPd        := qHead.pd
        memEffAddr   := qHead.eff
        memFunct3    := qHead.funct3
        reqAddrReg   := Cat(qHead.eff(31, 2), 0.U(2.W))
        memFwdData   := qHead.fwdData
        memFwdMask   := qHead.fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }.elsewhen(idleDirectLoadReq) {
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }.elsewhen(fastStart) {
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
  when(captureActiveLoad) {
    memIdx     := io.reqIdx
    memPd      := e0.pd
    memEffAddr := effAddr
    memFunct3  := e0.funct3
    reqAddrReg := wordAddr
    memFwdData := fwdData
    memFwdMask := fwdMask
  }
  when(fastStart) {
    memIdx     := io.fastIdx
    memPd      := io.fastEntry.pd
    memEffAddr := fastEffAddr
    memFunct3  := io.fastEntry.funct3
    reqAddrReg := fastWord
    memFwdData := 0.U
    memFwdMask := 0.U
  }
  when(fastDup) {
    memFwdData := fwdData
    memFwdMask := fwdMask
  }
  fastDup  := fastStart
  memState := nextMemState
  when(io.trapValid) {
    memKilled := false.B
  }.elsewhen(
    io.branchFlush &&
      (memState === memLoadReq || memState === memLoadRsp) &&
      LsuUtils.youngerThan(memIdx, io.head, branchAge),
  ) {
    memKilled := true.B
  }.elsewhen(memState === memIdle) {
    memKilled := false.B
  }

  val lqTailNext = (lqTail + 1.U)(lqPtrW - 1, 0)
  val lqHeadNext = (lqHead + 1.U)(lqPtrW - 1, 0)
  when(io.trapValid) {
    lqHead      := 0.U
    lqTail      := 0.U
    lqCount     := 0.U
    lqSkipValid := false.B
  }.otherwise {
    // The tail slot is free whenever the queue is not full; writing it
    // unconditionally keeps the RAM enable off the forwarding/AGU path.
    when(!lqFull && lqWriteTail) {
      lqEntries.write(lqTail, lqPushEntry)
    }
    when(io.branchFlush) {
      for (i <- 0 until lqDepth) {
        val offset = (i.U - lqHead)(lqPtrW - 1, 0)
        val live   = offset < lqCount
        when(live && LsuUtils.youngerThan(lqIdx(i), io.head, branchAge)) {
          lqKilled(i) := true.B
        }
      }
    }
    when(lqSkipValid) {
      lqKilled(lqSkipSlot) := true.B
    }
    when(lqWriteTail) {
      lqIdx(lqTail)    := io.reqIdx
      lqKilled(lqTail) := false.B
    }
    lqSkipValid := lqSkipPush
    lqSkipSlot  := lqTail
    when(lqPush) {
      lqTail := lqTailNext
    }
    when(lqPop) {
      lqKilled(lqHead) := false.B
      lqHead           := lqHeadNext
    }
    lqCount := lqCount + lqPush.asUInt - lqPop.asUInt
  }
}
