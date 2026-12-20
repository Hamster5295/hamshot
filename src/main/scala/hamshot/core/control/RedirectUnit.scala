package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuRecover
import hamshot.core.rob.RobConfig

class RedirectUnitIO(implicit p: HamshotParameter) extends Bundle {
  val branchFlush         = Input(Bool())
  val branchFlushIdx      = Input(UInt(RobConfig.IdxWidth.W))
  val branchFlushTarget   = Input(UInt(32.W))
  val branchFlushPc       = Input(UInt(32.W))
  val branchFlushTaken    = Input(Bool())
  val branchFlushBhtIndex = Input(UInt(p.Branch.Gshare.GhrWidth.W))
  val branchFlushRasPtr   = Input(UInt(p.Branch.RetAddrStack.PtrWidth.W))
  val branchFlushKind     = Input(UInt(2.W))

  val trapValid = Input(Bool())
  val trapPc    = Input(UInt(32.W))
  val mretExec  = Input(Bool())
  val mretPc    = Input(UInt(32.W))

  val pipelineFlushNow   = Input(Bool())
  val pipelineFlushPcNow = Input(UInt(32.W))

  val fetchFlushReq   = Input(Bool())
  val fetchFlushReady = Input(Bool())

  val branchFlushQ       = Output(Bool())
  val branchFlushIdxQ    = Output(UInt(RobConfig.IdxWidth.W))
  val branchFlushTargetQ = Output(UInt(32.W))
  val branchFlushTakenQ  = Output(Bool())
  val bpuRecover         = Output(Valid(new BpuRecover))

  val trapFlushQ   = Output(Bool())
  val trapPcQ      = Output(UInt(32.W))
  val mretFlushQ   = Output(Bool())
  val mretPcQ      = Output(UInt(32.W))
  val fenceiFlushQ = Output(Bool())
  val fencePcQ     = Output(UInt(32.W))
  val fetchFlush   = Output(Bool())
}

/** Registers pipeline redirects and assembles BPU recovery metadata. */
class RedirectUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new RedirectUnitIO)

  private val branchFlushQ         = RegNext(io.branchFlush, false.B)
  private val branchFlushIdxQ      = RegNext(io.branchFlushIdx)
  private val branchFlushTargetQ   = RegNext(io.branchFlushTarget)
  private val branchFlushPcQ       = RegNext(io.branchFlushPc)
  private val branchFlushTakenQ    = RegNext(io.branchFlushTaken)
  private val branchFlushBhtIndexQ = RegNext(io.branchFlushBhtIndex)
  private val branchFlushRasPtrQ   = RegNext(io.branchFlushRasPtr)
  private val branchFlushKindQ     = RegNext(io.branchFlushKind)

  private val trapFlushQ   = RegInit(false.B)
  private val trapPcQ      = RegInit(0.U(32.W))
  private val mretFlushQ   = RegInit(false.B)
  private val mretPcQ      = RegInit(0.U(32.W))
  private val fenceiFlushQ = RegInit(false.B)
  private val fencePcQ     = RegInit(0.U(32.W))

  trapFlushQ   := io.trapValid
  mretFlushQ   := io.mretExec
  fenceiFlushQ := io.pipelineFlushNow
  when(io.trapValid) {
    trapPcQ := io.trapPc
  }
  when(io.mretExec) {
    mretPcQ := io.mretPc
  }
  when(io.pipelineFlushNow) {
    fencePcQ := io.pipelineFlushPcNow
  }

  private val bpuRecover = WireDefault(0.U.asTypeOf(Valid(new BpuRecover)))
  bpuRecover.valid         := branchFlushQ
  bpuRecover.bits.pc       := branchFlushPcQ
  bpuRecover.bits.bhtIndex := branchFlushBhtIndexQ
  bpuRecover.bits.taken    := branchFlushTakenQ
  bpuRecover.bits.isBranch := branchFlushKindQ === 0.U
  bpuRecover.bits.rasPtr   := branchFlushRasPtrQ

  io.branchFlushQ       := branchFlushQ
  io.branchFlushIdxQ    := branchFlushIdxQ
  io.branchFlushTargetQ := branchFlushTargetQ
  io.branchFlushTakenQ  := branchFlushTakenQ
  io.bpuRecover         := bpuRecover
  io.trapFlushQ         := trapFlushQ
  io.trapPcQ            := trapPcQ
  io.mretFlushQ         := mretFlushQ
  io.mretPcQ            := mretPcQ
  io.fenceiFlushQ       := fenceiFlushQ
  io.fencePcQ           := fencePcQ
  io.fetchFlush         := io.fetchFlushReq && io.fetchFlushReady &&
    p.L1Cache.I.Enabled.B
}
