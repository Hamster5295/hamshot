package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.core.rob.Completion
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RobConfig
import hamshot.isa.TrapCause

/** Metadata for an issued uncached-memory/cache transaction. */
class DMemMeta(implicit p: HamshotParameters[_]) extends Bundle {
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
class LsuPipelined(implicit p: HamshotParameters[_]) extends LsuBase {
  val io = IO(new LsuIO)

  // Metadata State

  private val metaDepth  = 4
  private val metaCountW = log2Ceil(metaDepth + 1)

  private val meta      = Reg(Vec(metaDepth, new DMemMeta))
  private val metaCount = RegInit(0.U(metaCountW.W))
  private val metaEmpty = metaCount === 0.U
  private val metaFull  = metaCount === metaDepth.U

  private val storeInFlight = RegInit(false.B)
  private val draining      = RegInit(false.B)

  // Fast-Path Replay

  // Fast-path replay bookkeeping (EX-cycle request, AGU-cycle snapshot replay).
  private val fastReplayPending = RegInit(false.B)

  private val branchAge = io.branchFlush.bits.idx - io.head

  // Queues & Request Decode

  private val lq = Module(new LoadQueue)
  lq.io.head              := io.head
  lq.io.branchFlush.valid := io.branchFlush.valid
  lq.io.branchFlush.bits  := io.branchFlush.bits.idx
  lq.io.trapValid         := io.trapValid
  lq.io.skipPush          := false.B

  private val lqEmpty = lq.io.empty
  private val lqFull  = lq.io.full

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
  private val reqFlushed = io.branchFlush.valid &&
    LsuUtils.youngerThan(io.req.bits.idx, io.head, branchAge)
  private val reqValid = io.req.valid && !aguIsFast && !reqFlushed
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

  private val qHead       = lq.io.qHead
  private val qHeadKilled = lq.io.headKilled
  private val lqDropHead  = lq.io.dropHead

  private val storeRetire      = WireDefault(false.B)
  private val storeCommitStart = io.headStore.ready && !storeInFlight &&
    !draining && !io.trapValid && !io.branchFlush.valid && !metaFull

  private val fastStartBase = io.fastReq.valid &&
    io.fastReq.bits.entry.load && lqEmpty && !storeCommitStart &&
    !draining && !io.trapValid && !io.branchFlush.valid && !metaFull &&
    !(io.req.valid && io.req.bits.entry.load && !aguIsFast) &&
    !(io.req.valid && io.req.bits.entry.store && !aligned)
  private val fastStart = fastStartBase && fastAligned

  private val lqHeadIssueValid = !lqEmpty && !qHeadKilled &&
    !io.trapValid && !draining
  private val directLoadValid = loadNeedMemory && lqEmpty &&
    !draining

  // Request Arbitration

  // Request arbitration: head-store write, oldest queued load, direct AGU
  // load, or EX-cycle fast load. Stores have priority to unblock retirement.
  private val selStore  = storeCommitStart
  private val selQueued = !selStore && lqHeadIssueValid && !metaFull
  private val selFast   = !selStore && !selQueued && lqEmpty &&
    fastStart && !metaFull
  // Keep the fast alignment check off the request-address mux select. An
  // unaligned fast request has issueValid low, so its address is don't-care.
  private val selFastAddr = !selStore && !selQueued && lqEmpty &&
    fastStartBase && !metaFull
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
      Mux(selFastAddr, fastWord, wordAddr),
    ),
  )
  io.dmem.req.bits.wdata     := Mux(selStore, io.headStore.result, 0.U)
  io.dmem.req.bits.wstrb     := Mux(selStore, io.headStore.stStrb, 0.U)
  io.dmem.req.bits.atomic    := false.B
  io.dmem.req.bits.atomicOp  := 0.U
  io.dmem.req.bits.atomicSrc := 0.U

  // Metadata FIFO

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

  // Load Queue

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

  lq.io.push      := lqPush
  lq.io.pushEntry := lqPushEntry
  lq.io.pop       := lqPop

  // Response Assembly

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

  // An L0 fast-path response can return in the same cycle as the AGU replay
  // that supplies its store-forwarding snapshot. Use the live snapshot when
  // it matches the head entry instead of waiting for the registered update.
  private val respFwdHit = aguIsFast && !headMeta.isStore &&
    headMeta.idx === io.req.bits.idx
  private val respFwdData = Mux(respFwdHit, fwdData, headMeta.fwdData)
  private val respFwdMask = Mux(respFwdHit, fwdMask, headMeta.fwdMask)
  private val respMerged  =
    LsuUtils.mergeResponse(
      io.dmem.resp.bits.rdata,
      respFwdData,
      respFwdMask,
    )
  private val respLoaded =
    LsuUtils.extractLoad(respMerged, headMeta.eff, headMeta.funct3)

  // Completion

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

  fastReplayPending := (selFast && reqFire) && !io.trapValid

  // Metadata FIFO Update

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

  // Sequential Updates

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
