package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.DispatchEntry
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass

class DataAccessUnitIO(implicit p: HamshotParameter) extends Bundle {
  val dmem = new DataPort

  val alloc = Input(Vec(2, Valid(new DispatchEntry)))

  val head            = Input(UInt(RobConfig.IdxWidth.W))
  val tail            = Input(UInt(RobConfig.IdxWidth.W))
  val headEntry       = Input(new RetireEntry)
  val headPd          = Input(UInt(p.PhysWidth.W))
  val csrSource       = Input(UInt(32.W))
  val serialAtHead    = Input(Bool())
  val branchFlush     = Input(Bool())
  val branchFlushQ    = Input(Bool())
  val branchFlushIdxQ = Input(UInt(RobConfig.IdxWidth.W))
  val trapValid       = Input(Bool())

  val reqValid  = Input(Bool())
  val reqIdx    = Input(UInt(RobConfig.IdxWidth.W))
  val reqEntry  = Input(new LsuReq)
  val fastValid = Input(Bool())
  val fastIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val fastEntry = Input(new LsuReq)

  val comp               = Output(new Completion)
  val storeRetire        = Output(Bool())
  val storeFault         = Output(Bool())
  val storeFaultPage     = Output(Bool())
  val headStore          = Output(new HeadStoreView)
  val memBusy            = Output(Bool())
  val loadFull           = Output(Bool())
  val lateValid          = Output(Bool())
  val storeRespHandshake = Output(Bool())
  val lsuSync            = Output(new LsuSync)
  val bypassHit          = Output(Bool())
  val bypassData         = Output(UInt(32.W))
  val bypassEff          = Output(UInt(32.W))
  val bypassFunc         = Output(UInt(3.W))
  val storeSpace         = Output(UInt(3.W))
  val atomicComp         = Output(new Completion)
  val atomicReadSel2     = Output(Bool())
}

/** LSU, serialized atomic engine and ordered data-port router. */
class DataAccessUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new DataAccessUnitIO)

  private val lsu: LsuBase = if (p.L1Cache.D.Enabled) {
    Module(new LsuPipelined)
  } else {
    Module(new Lsu)
  }
  private val atomic = Module(new AtomicControl)

  lsu.io.tail           := io.tail
  lsu.io.head           := io.head
  lsu.io.branchFlushIdx := io.branchFlushIdxQ
  lsu.io.branchFlush    := io.branchFlushQ
  lsu.io.trapValid      := io.trapValid
  lsu.io.reqValid       := io.reqValid
  lsu.io.reqIdx         := io.reqIdx
  lsu.io.reqEntry       := io.reqEntry
  lsu.io.fastValid      := io.fastValid
  lsu.io.fastIdx        := io.fastIdx
  lsu.io.fastEntry      := io.fastEntry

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
  atomic.io.branchFlush  := io.branchFlush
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
  lsu.io.dmem.req.ready     := !atomicBus && io.dmem.req.ready
  atomic.io.dmem.req.ready  := atomicBus && io.dmem.req.ready
  lsu.io.dmem.resp.valid    := !atomicBus && io.dmem.resp.valid
  lsu.io.dmem.resp.bits     := io.dmem.resp.bits
  atomic.io.dmem.resp.valid := atomicBus && io.dmem.resp.valid
  atomic.io.dmem.resp.bits  := io.dmem.resp.bits

  io.comp               := lsu.io.comp
  io.storeRetire        := lsu.io.storeRetire
  io.storeFault         := lsu.io.storeFault
  io.storeFaultPage     := lsu.io.storeFaultPage
  io.headStore          := lsu.io.headStore
  io.memBusy            := lsu.io.memBusy
  io.loadFull           := lsu.io.loadFull
  io.lateValid          := lsu.io.lateValid
  io.storeRespHandshake := lsu.io.storeRespHandshake
  io.lsuSync            := lsu.io.sync
  io.bypassHit          := lsu.io.bypassHit
  io.bypassData         := lsu.io.bypassData
  io.bypassEff          := lsu.io.bypassEff
  io.bypassFunc         := lsu.io.bypassFunc
  io.storeSpace         := lsu.io.storeSpace
  io.atomicComp         := atomic.io.comp
  io.atomicReadSel2     := atomic.io.readSel2
}
