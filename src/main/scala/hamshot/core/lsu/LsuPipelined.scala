package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RobConfig
import hamshot.isa.TrapCause

/** Metadata for an issued uncached-memory/cache transaction. */
class DMemMeta(implicit p: HamshotParameter) extends Bundle {
  val isStore = Bool()
  val idx     = UInt(RobConfig.IdxWidth.W)
  val pd      = UInt(p.PhysWidth.W)
  val eff     = UInt(32.W)
  val funct3  = UInt(3.W)
  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)
  val killed  = Bool()
}

/**
  * Cache-enabled LSU with a pipelined load/store memory port.
  *
  * The data port accepts one request every cycle while load/store responses
  * are matched to an in-order metadata FIFO. Queued loads live in the load
  * queue until issued; store writes are issued in ROB order. Store-to-load
  * forwarding remains a single-cycle bypass in the AGU stage. The legacy
  * serialized LSU is kept unchanged for Cache.Enabled=false builds.
  */
class LsuPipelined(implicit p: HamshotParameter) extends LsuBase {
  val io = IO(new LsuIO)

  private val lqDepth    = 8
  private val lqPtrW     = log2Ceil(lqDepth)
  private val lqCountW   = log2Ceil(lqDepth + 1)
  private val metaDepth  = 4
  private val metaCountW = log2Ceil(metaDepth + 1)

  private val lqEntries = Mem(lqDepth, new LoadQueueEntry)
  private val lqHead    = RegInit(0.U(lqPtrW.W))
  private val lqTail    = RegInit(0.U(lqPtrW.W))
  private val lqCount   = RegInit(0.U(lqCountW.W))
  private val lqEmpty   = lqCount === 0.U
  private val lqFull    = lqCount === lqDepth.U
  private val lqIdx     = Reg(Vec(lqDepth, UInt(RobConfig.IdxWidth.W)))
  private val lqKilled  = RegInit(VecInit(Seq.fill(lqDepth)(false.B)))

  private val meta      = Reg(Vec(metaDepth, new DMemMeta))
  private val metaCount = RegInit(0.U(metaCountW.W))
  private val metaEmpty = metaCount === 0.U
  private val metaFull  = metaCount === metaDepth.U

  private val storeInFlight = RegInit(false.B)
  private val draining      = RegInit(false.B)

  // Fast-path replay bookkeeping (EX-cycle request, AGU-cycle snapshot replay).
  private val fastReplayPending = RegInit(false.B)

  private val branchAge = io.branchFlush.bits.idx - io.head

  private val sq = Module(new StoreQueue)
  LsuUtils.connectStoreQueue(sq, io)

  private val e0                  = io.req.bits.entry
  private val effAddr             = e0.effAddr
  private val wordAddr            = Cat(effAddr(31, 2), 0.U(2.W))
  private val (aligned, byteMask) = LsuUtils.alignInfo(e0.funct3, effAddr)

  private val fastEffAddr = io.fastReq.bits.entry.effAddr
  private val fastWord    = Cat(fastEffAddr(31, 2), 0.U(2.W))
  private val fastAligned =
    LsuUtils.isAligned(io.fastReq.bits.entry.funct3, fastEffAddr)

  private val storeData = LsuUtils.storeData(e0.storeDataRaw, effAddr)

  sq.io.wordAddr := wordAddr
  private val fwdData = sq.io.fwdData
  private val fwdMask = sq.io.fwdMask

  // The AGU replay of an EX-cycle fast load only supplies its store-forwarding
  // snapshot to the already-issued metadata entry.
  private val aguIsFast = fastReplayPending && io.req.valid &&
    io.req.bits.entry.load
  private val reqValid = io.req.valid && !aguIsFast
  if (p.Sim) when(io.branchFlush.valid && reqValid) {
    assert((io.req.bits.idx - io.head) < (io.branchFlush.bits.idx - io.head))
  }

  private val isLoad         = e0.load
  private val isStore        = e0.store
  private val loadStart      = reqValid && isLoad && aligned
  private val loadMisal      = reqValid && isLoad && !aligned
  private val loadFwdCovered = (fwdMask & byteMask) === byteMask
  private val newLoadKilled  =
    io.branchFlush.valid &&
      LsuUtils.youngerThan(io.req.bits.idx, io.head, branchAge)
  private val loadBypassStart = loadStart && loadFwdCovered
  private val loadNeedMemory  =
    loadStart && !loadFwdCovered && !newLoadKilled
  private val storeExecStart = reqValid && isStore && aligned
  private val storeMisal     = reqValid && isStore && !aligned

  sq.io.write.valid     := storeExecStart
  sq.io.write.bits.data := storeData
  sq.io.write.bits.strb := byteMask

  private val qHead       = lqEntries(lqHead)
  private val qHeadKilled = !lqEmpty &&
    (lqKilled(lqHead) ||
      (io.branchFlush.valid &&
        LsuUtils.youngerThan(qHead.idx, io.head, branchAge)))
  private val lqDropHead = !lqEmpty && !io.trapValid && qHeadKilled

  private val storeRetire      = WireDefault(false.B)
  private val storeCommitStart = io.headStore.ready && !storeInFlight &&
    !draining && !io.trapValid && !io.branchFlush.valid && !metaFull

  private val fastStart = io.fastReq.valid && io.fastReq.bits.entry.load &&
    fastAligned && lqEmpty && !storeCommitStart && !draining &&
    !io.trapValid && !io.branchFlush.valid && !metaFull &&
    !(io.req.valid && io.req.bits.entry.load && !aguIsFast) &&
    !(io.req.valid && io.req.bits.entry.store && !aligned)

  private val lqHeadIssueValid = !lqEmpty && !qHeadKilled &&
    !io.trapValid && !draining
  private val directLoadValid = loadNeedMemory && lqEmpty &&
    !draining

  // Request arbitration: head-store write, oldest queued load, direct AGU
  // load, or EX-cycle fast load. Stores have priority to unblock retirement.
  private val selStore  = storeCommitStart
  private val selQueued = !selStore && lqHeadIssueValid && !metaFull
  private val selFast   = !selStore && !selQueued && lqEmpty &&
    fastStart && !metaFull
  private val selDirect = !selStore && !selQueued && !selFast &&
    lqEmpty && directLoadValid && !metaFull

  private val issueValid = (selStore || selQueued || selFast || selDirect) &&
    !io.trapValid && !draining && !metaFull

  io.dmem.req.valid      := issueValid
  io.dmem.req.bits.write := selStore
  io.dmem.req.bits.addr  := Mux(
    selStore,
    io.headStore.targetAddr,
    Mux(
      selQueued,
      Cat(qHead.eff(31, 2), 0.U(2.W)),
      Mux(selFast, fastWord, wordAddr),
    ),
  )
  io.dmem.req.bits.wdata     := Mux(selStore, io.headStore.result, 0.U)
  io.dmem.req.bits.wstrb     := Mux(selStore, io.headStore.stStrb, 0.U)
  io.dmem.req.bits.atomic    := false.B
  io.dmem.req.bits.atomicOp  := 0.U
  io.dmem.req.bits.atomicSrc := 0.U

  private val reqFire  = issueValid && io.dmem.req.fire
  private val metaPush = reqFire
  private val metaPop  = !metaEmpty && io.dmem.resp.valid &&
    io.dmem.resp.ready

  private val pushMeta = Wire(new DMemMeta)
  pushMeta.isStore := selStore
  pushMeta.idx     := Mux(
    selStore,
    io.head,
    Mux(
      selFast,
      io.fastReq.bits.idx,
      Mux(selQueued, qHead.idx, io.req.bits.idx),
    ),
  )
  pushMeta.pd := Mux(
    selStore,
    0.U,
    Mux(
      selFast,
      io.fastReq.bits.entry.pd,
      Mux(selQueued, qHead.pd, e0.pd),
    ),
  )
  pushMeta.eff := Mux(
    selStore,
    io.headStore.targetAddr,
    Mux(
      selFast,
      fastEffAddr,
      Mux(selQueued, qHead.eff, effAddr),
    ),
  )
  pushMeta.funct3 := Mux(
    selStore,
    0.U,
    Mux(
      selFast,
      io.fastReq.bits.entry.funct3,
      Mux(selQueued, qHead.funct3, e0.funct3),
    ),
  )
  pushMeta.fwdData := Mux(
    selStore,
    0.U,
    Mux(selFast, 0.U, Mux(selQueued, qHead.fwdData, fwdData)),
  )
  pushMeta.fwdMask := Mux(
    selStore,
    0.U(4.W),
    Mux(selFast, 0.U(4.W), Mux(selQueued, qHead.fwdMask, fwdMask)),
  )
  pushMeta.killed := false.B

  // Load queue push/pop.
  private val lqPush = loadNeedMemory && !(selDirect && reqFire) &&
    !io.trapValid
  private val lqPop       = (selQueued && reqFire) || lqDropHead
  private val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx     := io.req.bits.idx
  lqPushEntry.eff     := effAddr
  lqPushEntry.fwdData := fwdData
  lqPushEntry.fwdMask := fwdMask
  lqPushEntry.funct3  := e0.funct3
  lqPushEntry.pd      := e0.pd

  // Response metadata and completion assembly.
  private val headMeta    = meta(0)
  private val metaLive    = !metaEmpty
  private val headKilled  = headMeta.killed
  private val discardLoad =
    headKilled || draining
  // Hold all responses for the redirect cycle. Older entries survive and
  // complete next cycle while younger entries are marked killed in the
  // metadata FIFO at the same edge. This keeps the ROB-index comparison off
  // the completion-valid path into the load wakeup logic.
  io.dmem.resp.ready := metaLive && !io.branchFlush.valid

  private val respFire = metaLive && io.dmem.resp.valid &&
    io.dmem.resp.ready

  private val respMerged =
    LsuUtils.mergeResponse(
      io.dmem.resp.bits.rdata,
      headMeta.fwdData,
      headMeta.fwdMask,
    )
  private val respLoaded =
    LsuUtils.extractLoad(respMerged, headMeta.eff, headMeta.funct3)

  private val comp = WireDefault(0.U.asTypeOf(new Completion))
  private val sync = WireDefault(0.U.asTypeOf(new LsuSync))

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

  private val loadRespValid  = respFire && !headMeta.isStore && !discardLoad
  private val storeRespValid = respFire && headMeta.isStore && !draining &&
    !headKilled

  comp.idx := headMeta.idx
  comp.pd  := headMeta.pd
  when(loadRespValid) {
    comp.valid := true.B
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := Mux(
        io.dmem.resp.bits.pageFault,
        TrapCause.LoadPageFault.U,
        TrapCause.LoadAccessFault.U,
      )
      comp.tval := headMeta.eff
    }.otherwise {
      comp.result := respLoaded
    }
  }

  storeRetire := storeRespValid && !io.dmem.resp.bits.fault &&
    !io.trapValid
  private val storeFaultWire = storeRespValid && io.dmem.resp.bits.fault
  sq.io.retire := storeRetire

  io.comp               := comp
  io.sync               := sync
  io.bypassHit          := loadBypassStart
  io.bypassData         := fwdData
  io.bypassEff          := effAddr
  io.bypassFunc         := e0.funct3
  io.lateValid          := loadRespValid && !io.dmem.resp.bits.fault
  io.memBusy            := !lqEmpty || !metaEmpty || storeInFlight || draining
  io.storeRespHandshake := storeRespValid
  io.storeRetire        := storeRetire
  io.storeFault         := storeFaultWire
  io.storeFaultPage     := storeFaultWire && io.dmem.resp.bits.pageFault
  io.loadFull           := lqFull || draining
  io.idle               := metaEmpty && lqEmpty && !storeInFlight &&
    !draining && !fastReplayPending

  // Load queue bookkeeping.
  private val lqHeadNext = (lqHead + 1.U)(lqPtrW - 1, 0)
  private val lqTailNext = (lqTail + 1.U)(lqPtrW - 1, 0)
  when(io.trapValid) {
    lqHead  := 0.U
    lqTail  := 0.U
    lqCount := 0.U
  }.otherwise {
    when(!lqFull && lqPush) {
      lqEntries.write(lqTail, lqPushEntry)
    }
    when(io.branchFlush.valid) {
      for (i <- 0 until lqDepth) {
        val offset = (i.U - lqHead)(lqPtrW - 1, 0)
        val live   = offset < lqCount
        when(live && LsuUtils.youngerThan(lqIdx(i), io.head, branchAge)) {
          lqKilled(i) := true.B
        }
      }
    }
    when(lqPush) {
      lqIdx(lqTail)    := io.req.bits.idx
      lqKilled(lqTail) := false.B
    }
    when(lqPop) {
      lqKilled(lqHead) := false.B
      lqHead           := lqHeadNext
    }
    when(lqPush) {
      lqTail := lqTailNext
    }
    lqCount := lqCount + lqPush.asUInt - lqPop.asUInt
  }

  fastReplayPending := (selFast && reqFire) && !io.trapValid

  // Shift-register metadata FIFO with the head entry at index 0. Keeping the
  // head fixed avoids an 8:1 mux on the completion-valid path into the ROB.
  private val metaNext  = Wire(Vec(metaDepth, new DMemMeta))
  private val pushIndex = metaCount - metaPop.asUInt
  for (i <- 0 until metaDepth) {
    val src = if (i + 1 < metaDepth) {
      Mux(metaPop, meta(i + 1), meta(i))
    } else {
      meta(i)
    }
    val killNow = io.branchFlush.valid && !src.isStore &&
      LsuUtils.youngerThan(src.idx, io.head, branchAge)
    val fwdUpdate = aguIsFast && !src.isStore &&
      src.idx === io.req.bits.idx
    metaNext(i)         := src
    metaNext(i).killed  := src.killed || killNow
    metaNext(i).fwdData := Mux(fwdUpdate, fwdData, src.fwdData)
    metaNext(i).fwdMask := Mux(fwdUpdate, fwdMask, src.fwdMask)
    when(metaPush && pushIndex === i.U) {
      metaNext(i) := pushMeta
    }
  }
  meta      := metaNext
  metaCount := metaCount + metaPush.asUInt - metaPop.asUInt

  when(selStore && reqFire) {
    storeInFlight := true.B
  }.elsewhen(storeRespValid) {
    storeInFlight := false.B
  }

  when(io.trapValid) {
    storeInFlight     := false.B
    fastReplayPending := false.B
    draining          := metaCount =/= 0.U
  }.elsewhen(draining && metaCount === 0.U) {
    draining := false.B
  }
}
