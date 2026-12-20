package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.CommitTrace
import hamshot.HamshotParameter
import hamshot.SimPort
import hamshot.cache.CacheStats
import hamshot.core.BranchFlushPayload
import hamshot.core.CsrState
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RetireEntry
import hamshot.isa.OpClass

class SimMonitorIO(implicit p: HamshotParameter) extends Bundle {
  val sim = Output(new SimPort)

  val trapValid     = Input(Bool())
  val trapInterrupt = Input(Bool())
  val trapEpc       = Input(UInt(32.W))
  val trapInst      = Input(UInt(32.W))

  val canCommit0 = Input(Bool())
  val canCommit1 = Input(Bool())
  val headEntry  = Input(new RetireEntry)
  val eHead1     = Input(new RetireEntry)
  val headStore  = Input(new HeadStoreView)

  val archPc  = Input(UInt(32.W))
  val intRegs = Input(Vec(32, UInt(32.W)))
  val fpRegs  = Input(Vec(32, UInt(32.W)))
  val csrs    = Input(new CsrState)

  val branchResolved = Input(Bool())
  val branchFlush    = Input(Valid(new BranchFlushPayload))
  val issueCount     = Input(UInt(2.W))
  val dispatchCount  = Input(UInt(2.W))

  val stallFetchEmpty = Input(Bool())
  val stallRobFull    = Input(Bool())
  val serializeActive = Input(Bool())
  val serialAtHead    = Input(Bool())
  val stallMem        = Input(Bool())
  val stallMdu        = Input(Bool())

  val issue0          = Input(Bool())
  val issue1          = Input(Bool())
  val stallStageLoad  = Input(Bool())
  val stallStageAsync = Input(Bool())
  val stallStageStore = Input(Bool())

  val robReady   = Input(Bool())
  val robWaiting = Input(Bool())

  val icacheStats = Input(new CacheStats)
  val dcacheStats = Input(new CacheStats)
}

/** Simulation-only commit trace and performance-monitor output. */
class SimMonitor(implicit p: HamshotParameter) extends Module {
  val io = IO(new SimMonitorIO)

  private val head = io.headEntry
  private val e1   = io.eHead1

  private val trace = WireDefault(0.U.asTypeOf(new CommitTrace))
  when(io.trapValid) {
    trace.valid     := true.B
    trace.pc        := io.trapEpc
    trace.inst      := io.trapInst
    trace.trap      := true.B
    trace.interrupt := io.trapInterrupt
  }.otherwise {
    when(io.canCommit0) {
      trace.valid := true.B
      trace.pc    := head.pc
      trace.inst  := head.inst
      when(head.info.opClass === OpClass.store) {
        trace.store     := true.B
        trace.storeAddr := io.headStore.targetAddr
        trace.storeData := io.headStore.result
        trace.storeStrb := io.headStore.stStrb
      }.otherwise {
        trace.regWrite := head.info.writeRd && head.info.rd =/= 0.U
        trace.rd       := head.info.rd
        trace.wdata    := head.result
      }
    }
    when(io.canCommit1) {
      trace.valid1    := true.B
      trace.pc1       := e1.pc
      trace.inst1     := e1.inst
      trace.regWrite1 := e1.info.writeRd && e1.info.rd =/= 0.U
      trace.rd1       := e1.info.rd
      trace.wdata1    := e1.result
    }
  }

  io.sim.trace            := trace
  io.sim.state.pc         := io.archPc
  io.sim.state.regs       := io.intRegs
  io.sim.state.fregs      := io.fpRegs
  io.sim.state.csrs       := io.csrs
  io.sim.stats.branch     := io.branchResolved
  io.sim.stats.branchMiss := io.branchFlush.valid
  io.sim.stats.redirect   := io.branchFlush.valid
  io.sim.stats.issue      := io.issueCount
  io.sim.stats.dispatch   := io.dispatchCount

  io.sim.stats.stallFetchEmpty  := io.stallFetchEmpty
  io.sim.stats.stallRobFull     := io.stallRobFull
  io.sim.stats.stallDependency  := io.robWaiting && !io.robReady
  io.sim.stats.stallSerial      := io.serializeActive || io.serialAtHead
  io.sim.stats.stallMem         := io.stallMem
  io.sim.stats.stallMdu         := io.stallMdu
  io.sim.stats.issue0           := io.issue0
  io.sim.stats.issue1           := io.issue1
  io.sim.stats.stallStageLoad   := io.stallStageLoad
  io.sim.stats.stallStageAsync  := io.stallStageAsync
  io.sim.stats.stallStageStore  := io.stallStageStore
  io.sim.stats.branchMissBranch :=
    io.branchFlush.valid && io.branchFlush.bits.kind === 0.U
  io.sim.stats.branchMissJal :=
    io.branchFlush.valid && io.branchFlush.bits.kind === 1.U
  io.sim.stats.branchMissJalr :=
    io.branchFlush.valid && io.branchFlush.bits.kind === 2.U
  io.sim.stats.stallStruct   := io.robReady && !io.issue0
  io.sim.stats.stallSrcEmpty := !io.robWaiting
  io.sim.stats.icacheHit     := io.icacheStats.hit
  io.sim.stats.icacheMiss    := io.icacheStats.miss
  io.sim.stats.dcacheHit     := io.dcacheStats.hit
  io.sim.stats.dcacheMiss    := io.dcacheStats.miss
}
