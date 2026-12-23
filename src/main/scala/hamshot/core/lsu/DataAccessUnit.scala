package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.core.BranchFlushPayload
import hamshot.core.rob.Completion
import hamshot.core.rob.DispatchEntry
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass

class DataAccessUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
  val dmem = new DataPort

  val alloc = Input(Vec(2, Valid(new DispatchEntry)))

  val head         = Input(UInt(RobConfig.IdxWidth.W))
  val tail         = Input(UInt(RobConfig.IdxWidth.W))
  val headEntry    = Input(new RetireEntry)
  val headPd       = Input(UInt(p.PhysWidth.W))
  val csrSource    = Input(UInt(32.W))
  val serialAtHead = Input(Bool())
  val branchFlush  = Input(Valid(new BranchFlushPayload))
  val branchFlushQ = Input(Valid(new BranchFlushPayload))
  val trapValid    = Input(Bool())

  val req     = Input(Valid(new LsuIssueReq))
  val fastReq = Input(Valid(new LsuIssueReq))

  val comp           = Output(new Completion)
  val lsuFeedback    = Output(new LsuFeedback)
  val storeCommit    = Output(new StoreCommitStatus)
  val memBusy        = Output(Bool())
  val storeSpace     = Output(UInt(3.W))
  val atomicComp     = Output(new Completion)
  val atomicReadSel2 = Output(Bool())
}

/** LSU, serialized atomic engine and ordered data-port router. */
class DataAccessUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new DataAccessUnitIO)

  private val lsu: LsuBase = if (p.L1Cache.D.Enabled) {
    Module(new LsuPipelined)
  } else {
    Module(new Lsu)
  }
  private val atomic = Module(new AtomicControl)

  lsu.io.tail        := io.tail
  lsu.io.head        := io.head
  lsu.io.branchFlush := io.branchFlushQ
  lsu.io.trapValid   := io.trapValid
  lsu.io.req         := io.req
  lsu.io.fastReq     := io.fastReq

  for (i <- 0 until 2) {
    lsu.io.allocStore(i) :=
      io.alloc(i).valid && !io.alloc(i).bits.exc &&
        io.alloc(i).bits.info.opClass === OpClass.store
  }

  atomic.io.headEntry    := io.headEntry
  atomic.io.serialAtHead := io.serialAtHead
  atomic.io.head         := io.head
  atomic.io.headPd       := io.headPd
  atomic.io.csrSource    := io.csrSource
  atomic.io.lsuIdle      := lsu.io.idle
  atomic.io.trapValid    := io.trapValid
  atomic.io.branchFlush  := io.branchFlush.valid
  atomic.io.storeRetire  := lsu.io.storeRetire
  atomic.io.storeAddr    := lsu.io.headStore.targetAddr

  // Dispatch reserves SQ entries in program order, even for out-of-order fills.
  // The serialized head-only atomic engine borrows the ordered data port while
  // active; the ordinary LSU is idle at that point.
  private val atomicBus = atomic.io.busActive
  io.dmem.req.valid :=
    Mux(atomicBus, atomic.io.dmem.req.valid, lsu.io.dmem.req.valid)
  io.dmem.req.bits :=
    Mux(atomicBus, atomic.io.dmem.req.bits, lsu.io.dmem.req.bits)
  io.dmem.resp.ready :=
    Mux(atomicBus, atomic.io.dmem.resp.ready, lsu.io.dmem.resp.ready)
  lsu.io.dmem.req.ready    := !atomicBus && io.dmem.req.ready
  atomic.io.dmem.req.ready := atomicBus && io.dmem.req.ready
  // The LSU is idle whenever the atomic engine owns the data bus, so an
  // atomic response cannot match a live LSU metadata entry. Feed responses
  // without gating on atomicBus to keep the atomic FSM off the LSU completion
  // and wakeup path.
  lsu.io.dmem.resp.valid    := io.dmem.resp.valid
  lsu.io.dmem.resp.bits     := io.dmem.resp.bits
  atomic.io.dmem.resp.valid := atomicBus && io.dmem.resp.valid
  atomic.io.dmem.resp.bits  := io.dmem.resp.bits

  io.comp                           := lsu.io.comp
  io.lsuFeedback.compBusy           := lsu.io.comp.valid
  io.lsuFeedback.lateValid          := lsu.io.lateValid
  io.lsuFeedback.storeRespHandshake := lsu.io.storeRespHandshake
  io.lsuFeedback.loadFull           := lsu.io.loadFull
  io.lsuFeedback.sync               := lsu.io.sync
  io.lsuFeedback.bypass.hit         := lsu.io.bypassHit
  io.lsuFeedback.bypass.data        := lsu.io.bypassData
  io.lsuFeedback.bypass.eff         := lsu.io.bypassEff
  io.lsuFeedback.bypass.func        := lsu.io.bypassFunc
  io.storeCommit.retire             := lsu.io.storeRetire
  io.storeCommit.fault              := lsu.io.storeFault
  io.storeCommit.faultPage          := lsu.io.storeFaultPage
  io.storeCommit.headStore          := lsu.io.headStore
  io.memBusy                        := lsu.io.memBusy
  io.storeSpace                     := lsu.io.storeSpace
  io.atomicComp                     := atomic.io.comp
  io.atomicReadSel2                 := atomic.io.readSel2
}
