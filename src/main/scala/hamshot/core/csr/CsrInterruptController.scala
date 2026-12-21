package hamshot.core.csr

import chisel3._
import chisel3.util._
import hamshot.isa.Priv

class CsrInterruptControllerIO extends Bundle {
  val interrupts = Input(new InterruptInputs)

  val ssip     = Input(Bool())
  val stip     = Input(Bool())
  val seipSoft = Input(Bool())

  val mie       = Input(UInt(32.W))
  val mideleg   = Input(UInt(32.W))
  val priv      = Input(UInt(2.W))
  val mstatus   = Input(UInt(32.W))
  val trapValid = Input(Bool())

  val mip = Output(UInt(32.W))
  val irq = Output(Valid(UInt(6.W)))
}

/** Interrupt pending aggregation, delegation and priority arbitration. */
class CsrInterruptController extends Module {
  val io = IO(new CsrInterruptControllerIO)

  val privM = io.priv === Priv.M
  val privS = io.priv === Priv.S

  val seip = io.interrupts.supervisorExternal || io.seipSoft
  val mip  = Cat(
    0.U(20.W),
    io.interrupts.external,
    0.U(1.W),
    seip,
    0.U(1.W),
    io.interrupts.timer,
    0.U(1.W),
    io.stip,
    0.U(1.W),
    io.interrupts.software,
    0.U(1.W),
    io.ssip,
    0.U(1.W),
  )
  val pending = mip & io.mie & "h00000aaa".U

  val mInterruptEnable = !privM || io.mstatus(3)
  val sInterruptEnable = !privS || io.mstatus(1)

  def supervisorIrqPending(bit: Int): Bool = {
    val delegated = io.mideleg(bit)
    val enabled   = Mux(delegated, !privM && sInterruptEnable, mInterruptEnable)
    pending(bit) && enabled
  }

  val irqMei   = pending(11) && mInterruptEnable
  val irqMsi   = pending(3) && mInterruptEnable
  val irqMti   = pending(7) && mInterruptEnable
  val irqSei   = supervisorIrqPending(9)
  val irqSsi   = supervisorIrqPending(1)
  val irqSti   = supervisorIrqPending(5)
  val irqValid = irqMei || irqMsi || irqMti || irqSei || irqSsi || irqSti
  val irqBits  = Mux(
    irqMei,
    11.U,
    Mux(
      irqMsi,
      3.U,
      Mux(
        irqMti,
        7.U,
        Mux(irqSei, 9.U, Mux(irqSsi, 1.U, Mux(irqSti, 5.U, 0.U))),
      ),
    ),
  )

  // Register the arbitrated interrupt request. This removes privilege/delegation
  // decode from the same-cycle trap/issue cone; interrupt recognition latency
  // increases by one cycle, which is architectural margin between instructions.
  val irqValidReg = RegInit(false.B)
  val irqBitsReg  = RegInit(0.U(6.W))
  // Drop the registered request on the trap edge so a stale interrupt cannot
  // be accepted again in the first handler cycle before MIE is re-evaluated.
  irqValidReg  := irqValid && !io.trapValid
  irqBitsReg   := irqBits
  io.mip       := mip
  io.irq.valid := irqValidReg
  io.irq.bits  := irqBitsReg
}
