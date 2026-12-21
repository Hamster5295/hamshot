package hamshot.core.ctrl

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.BranchFlushPayload
import hamshot.core.PcRedirect
import hamshot.core.frontend.branch.BpuRecover
import hamshot.core.rob.RobConfig

class RedirectUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
  val branchFlush = Input(Valid(new BranchFlushPayload))

  val trapRedirect  = Input(Valid(new PcRedirect))
  val mretRedirect  = Input(Valid(new PcRedirect))
  val pipelineFlush = Input(Valid(new PcRedirect))

  val fetchFlushReq   = Input(Bool())
  val fetchFlushReady = Input(Bool())

  val branchFlushQ = Output(Valid(new BranchFlushPayload))
  val bpuRecover   = Output(Valid(new BpuRecover))

  val trapRedirectQ  = Output(Valid(new PcRedirect))
  val mretRedirectQ  = Output(Valid(new PcRedirect))
  val pipelineFlushQ = Output(Valid(new PcRedirect))
  val fetchFlush     = Output(Bool())
}

/** Registers pipeline redirects and assembles BPU recovery metadata. */
class RedirectUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new RedirectUnitIO)

  private val branchFlushValidQ    = RegNext(io.branchFlush.valid, false.B)
  private val branchFlushIdxQ      = RegNext(io.branchFlush.bits.idx)
  private val branchFlushTargetQ   = RegNext(io.branchFlush.bits.target)
  private val branchFlushPcQ       = RegNext(io.branchFlush.bits.pc)
  private val branchFlushTakenQ    = RegNext(io.branchFlush.bits.taken)
  private val branchFlushBhtIndexQ = RegNext(io.branchFlush.bits.bhtIndex)
  private val branchFlushRasPtrQ   = RegNext(io.branchFlush.bits.rasPtr)
  private val branchFlushKindQ     = RegNext(io.branchFlush.bits.kind)

  private val trapValidQ  = RegInit(false.B)
  private val trapPcQ     = RegInit(0.U(32.W))
  private val mretValidQ  = RegInit(false.B)
  private val mretPcQ     = RegInit(0.U(32.W))
  private val flushValidQ = RegInit(false.B)
  private val flushPcQ    = RegInit(0.U(32.W))

  trapValidQ  := io.trapRedirect.valid
  mretValidQ  := io.mretRedirect.valid
  flushValidQ := io.pipelineFlush.valid
  when(io.trapRedirect.valid) {
    trapPcQ := io.trapRedirect.bits.pc
  }
  when(io.mretRedirect.valid) {
    mretPcQ := io.mretRedirect.bits.pc
  }
  when(io.pipelineFlush.valid) {
    flushPcQ := io.pipelineFlush.bits.pc
  }

  private val bpuRecover = WireDefault(0.U.asTypeOf(Valid(new BpuRecover)))
  bpuRecover.valid         := branchFlushValidQ
  bpuRecover.bits.pc       := branchFlushPcQ
  bpuRecover.bits.bhtIndex := branchFlushBhtIndexQ
  bpuRecover.bits.taken    := branchFlushTakenQ
  bpuRecover.bits.isBranch := branchFlushKindQ === 0.U
  bpuRecover.bits.rasPtr   := branchFlushRasPtrQ

  io.branchFlushQ.valid         := branchFlushValidQ
  io.branchFlushQ.bits.idx      := branchFlushIdxQ
  io.branchFlushQ.bits.target   := branchFlushTargetQ
  io.branchFlushQ.bits.pc       := branchFlushPcQ
  io.branchFlushQ.bits.taken    := branchFlushTakenQ
  io.branchFlushQ.bits.bhtIndex := branchFlushBhtIndexQ
  io.branchFlushQ.bits.rasPtr   := branchFlushRasPtrQ
  io.branchFlushQ.bits.kind     := branchFlushKindQ
  io.bpuRecover                 := bpuRecover
  io.trapRedirectQ.valid        := trapValidQ
  io.trapRedirectQ.bits.pc      := trapPcQ
  io.mretRedirectQ.valid        := mretValidQ
  io.mretRedirectQ.bits.pc      := mretPcQ
  io.pipelineFlushQ.valid       := flushValidQ
  io.pipelineFlushQ.bits.pc     := flushPcQ
  io.fetchFlush                 := io.fetchFlushReq && io.fetchFlushReady &&
    p.L1Cache.I.Enabled.B
}
