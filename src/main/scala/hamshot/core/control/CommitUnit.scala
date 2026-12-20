package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuBhtUpdate
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass
import hamshot.isa.TrapCause
import hamshot.utils.CoreUtils.isCtrlClass
import hamshot.utils.CoreUtils.usesFpState

class TrapReport extends Bundle {
  val valid     = Bool()
  val interrupt = Bool()
  val cause     = UInt(6.W)
  val tval      = UInt(32.W)
  val epc       = UInt(32.W)
  val inst      = UInt(32.W)
}

class CommitUnitIO(implicit p: HamshotParameter) extends Bundle {
  val headEntry      = Input(new RetireEntry)
  val eHead1         = Input(new RetireEntry)
  val canCommit0     = Input(Bool())
  val canCommit1     = Input(Bool())
  val commitCount    = Input(UInt(2.W))
  val archPc         = Input(UInt(32.W))
  val robCount       = Input(UInt(RobConfig.CountWidth.W))
  val storeFault     = Input(Bool())
  val storeFaultPage = Input(Bool())
  val headStore      = Input(new HeadStoreView)
  val storeRetire    = Input(Bool())
  val csrIrq         = Input(Valid(UInt(6.W)))

  val trap       = Output(new TrapReport)
  val fpDirty    = Output(Bool())
  val fpFlags    = Output(Valid(UInt(5.W)))
  val instRetire = Output(UInt(2.W))
  val bhtUpdate  = Output(Vec(2, Valid(new BpuBhtUpdate)))
}

/** Trap arbitration and commit-time architectural side effects. */
class CommitUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new CommitUnitIO)

  private val head           = io.headEntry
  private val headValid      = head.valid
  private val headExc        = headValid && head.exc
  private val storeFaultTrap = io.storeFault && !headExc
  private val irqTake        =
    io.csrIrq.valid && io.robCount === 0.U && !headExc

  private val trap = WireDefault(0.U.asTypeOf(new TrapReport))
  when(headExc) {
    trap.valid     := true.B
    trap.interrupt := false.B
    trap.cause     := head.cause
    trap.tval      := head.result
    trap.epc       := head.pc
    trap.inst      := head.inst
  }.elsewhen(storeFaultTrap) {
    trap.valid     := true.B
    trap.interrupt := false.B
    trap.cause     := Mux(
      io.storeFaultPage,
      TrapCause.StorePageFault.U,
      TrapCause.StoreAccessFault.U,
    )
    trap.tval := Cat(
      io.headStore.targetAddr(31, 2),
      Mux(
        io.headStore.stStrb(0),
        0.U(2.W),
        Mux(
          io.headStore.stStrb(1),
          1.U(2.W),
          Mux(io.headStore.stStrb(2), 2.U(2.W), 3.U(2.W)),
        ),
      ),
    )
    trap.epc  := head.pc
    trap.inst := head.inst
  }.elsewhen(irqTake) {
    trap.valid     := true.B
    trap.interrupt := true.B
    trap.cause     := io.csrIrq.bits
    trap.tval      := 0.U
    trap.epc       := io.archPc
    trap.inst      := 0.U
  }
  io.trap := trap

  private val fpCommit0     = io.canCommit0 && usesFpState(head.info)
  private val fpCommit1     = io.canCommit1 && usesFpState(io.eHead1.info)
  private val fpStoreCommit = io.storeRetire && usesFpState(head.info)
  io.fpDirty := fpCommit0 || fpCommit1 || fpStoreCommit

  private val fpFlagsValid0 =
    io.canCommit0 && head.info.opClass === OpClass.fp
  private val fpFlagsValid1 =
    io.canCommit1 && io.eHead1.info.opClass === OpClass.fp
  io.fpFlags.valid := fpFlagsValid0 || fpFlagsValid1
  io.fpFlags.bits  :=
    Mux(fpFlagsValid0, head.fflags, 0.U(5.W)) |
      Mux(fpFlagsValid1, io.eHead1.fflags, 0.U(5.W))

  io.instRetire := io.commitCount

  private def commitBhtUpdate(
      e:     RetireEntry,
      valid: Bool,
  ): Valid[BpuBhtUpdate] = {
    val out      = WireDefault(0.U.asTypeOf(Valid(new BpuBhtUpdate)))
    val isBranch = e.info.opClass === OpClass.branch
    val isCtrl   = isCtrlClass(e.info.opClass)
    out.valid         := valid && e.valid && isCtrl && !e.exc
    out.bits.isBranch := isBranch
    out.bits.taken    := e.taken
    out.bits.bhtIndex := e.predBhtIndex
    out.bits.pc       := e.pc
    out
  }

  io.bhtUpdate(0) := commitBhtUpdate(head, io.canCommit0)
  io.bhtUpdate(1) := commitBhtUpdate(io.eHead1, io.canCommit1)
}
