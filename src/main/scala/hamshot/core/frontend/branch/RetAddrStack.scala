package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RetAddrStackIO(implicit p: HamshotParameter) extends Bundle {
  val top        = Output(UInt(32.W))
  val empty      = Output(Bool())
  val update     = Input(Vec(2, Valid(new BpuRasUpdate)))
  val recover    = Input(Valid(new BpuRecover))
  val checkpoint = Output(
    Vec(2, UInt(p.Branch.RetAddrStack.PtrWidth.W)),
  )
}

/**
  * Speculative return-address stack with even/odd banked distributed RAM.
  *
  * Two consecutive pushes target opposite banks, and the exported checkpoints
  * let redirect recovery restore the post-instruction stack pointer.
  */
class RetAddrStack(implicit p: HamshotParameter) extends Module {
  val io = IO(new RetAddrStackIO)

  private val param   = p.Branch.RetAddrStack
  private val half    = param.Depth / 2
  private val memEven = Mem(half, UInt(32.W))
  private val memOdd  = Mem(half, UInt(32.W))
  private val ptr     = RegInit(0.U(param.PtrWidth.W))
  private val empty   = ptr === 0.U
  private val full    = ptr(param.PtrWidth - 1)
  private val topIdx  = (ptr - 1.U)(param.IndexWidth - 1, 0)

  private def rasBankIdx(idx: UInt): UInt =
    if (param.IndexWidth == 1) 0.U
    else idx(param.IndexWidth - 1, 1)

  val top = Mux(
    topIdx(0),
    memOdd.read(rasBankIdx(topIdx)),
    memEven.read(rasBankIdx(topIdx)),
  )
  io.top   := top
  io.empty := empty

  val push0 = io.update(0).valid && io.update(0).bits.isCall &&
    !full
  val pop0 = io.update(0).valid && io.update(0).bits.isReturn &&
    !empty && !push0
  val rasPtr1 = Mux(
    push0,
    (ptr + 1.U)(param.PtrWidth - 1, 0),
    Mux(pop0, (ptr - 1.U)(param.PtrWidth - 1, 0), ptr),
  )
  val rasIdx0 = ptr(param.IndexWidth - 1, 0)
  val empty1  = rasPtr1 === 0.U
  val full1   = rasPtr1(param.PtrWidth - 1)
  val push1   = io.update(1).valid && io.update(1).bits.isCall && !full1
  val pop1    = io.update(1).valid && io.update(1).bits.isReturn &&
    !empty1 && !push1
  val rasPtr2 = Mux(
    push1,
    (rasPtr1 + 1.U)(param.PtrWidth - 1, 0),
    Mux(pop1, (rasPtr1 - 1.U)(param.PtrWidth - 1, 0), rasPtr1),
  )
  val rasIdx1     = rasPtr1(param.IndexWidth - 1, 0)
  val push0Even   = push0 && !rasIdx0(0)
  val push0Odd    = push0 && rasIdx0(0)
  val push1Even   = push1 && !rasIdx1(0)
  val push1Odd    = push1 && rasIdx1(0)
  val rasEvenIdx  = Mux(push0Even, rasBankIdx(rasIdx0), rasBankIdx(rasIdx1))
  val rasEvenData = Mux(
    push0Even,
    io.update(0).bits.retAddr,
    io.update(1).bits.retAddr,
  )
  val rasOddIdx  = Mux(push0Odd, rasBankIdx(rasIdx0), rasBankIdx(rasIdx1))
  val rasOddData = Mux(
    push0Odd,
    io.update(0).bits.retAddr,
    io.update(1).bits.retAddr,
  )
  when(push0Even || push1Even) {
    memEven.write(rasEvenIdx, rasEvenData)
  }
  when(push0Odd || push1Odd) {
    memOdd.write(rasOddIdx, rasOddData)
  }
  io.checkpoint(0) := rasPtr1
  io.checkpoint(1) := rasPtr2
  ptr              := Mux(io.recover.valid, io.recover.bits.rasPtr, rasPtr2)
}
