package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.BranchFlushPayload
import hamshot.core.frontend.BpuRecover
import hamshot.core.rob.RobConfig

class RedirectUnitIO(implicit p: HamshotParameter) extends Bundle {
  val branchFlush = Input(Valid(new BranchFlushPayload))

  val trapValid = Input(Bool())
  val trapPc    = Input(UInt(32.W))
  val mretExec  = Input(Bool())
  val mretPc    = Input(UInt(32.W))

  val pipelineFlushNow   = Input(Bool())
  val pipelineFlushPcNow = Input(UInt(32.W))

  val fetchFlushReq   = Input(Bool())
  val fetchFlushReady = Input(Bool())

  val branchFlushQ = Output(Valid(new BranchFlushPayload))
  val bpuRecover   = Output(Valid(new BpuRecover))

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

  private val branchFlushValidQ    = RegNext(io.branchFlush.valid, false.B)
  private val branchFlushIdxQ      = RegNext(io.branchFlush.bits.idx)
  private val branchFlushTargetQ   = RegNext(io.branchFlush.bits.target)
  private val branchFlushPcQ       = RegNext(io.branchFlush.bits.pc)
  private val branchFlushTakenQ    = RegNext(io.branchFlush.bits.taken)
  private val branchFlushBhtIndexQ = RegNext(io.branchFlush.bits.bhtIndex)
  private val branchFlushRasPtrQ   = RegNext(io.branchFlush.bits.rasPtr)
  private val branchFlushKindQ     = RegNext(io.branchFlush.bits.kind)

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
  io.trapFlushQ                 := trapFlushQ
  io.trapPcQ                    := trapPcQ
  io.mretFlushQ                 := mretFlushQ
  io.mretPcQ                    := mretPcQ
  io.fenceiFlushQ               := fenceiFlushQ
  io.fencePcQ                   := fencePcQ
  io.fetchFlush                 := io.fetchFlushReq && io.fetchFlushReady &&
    p.L1Cache.I.Enabled.B
}
