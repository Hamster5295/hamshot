package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RasIO(implicit p: HamshotParameter) extends Bundle {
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
class Ras(implicit p: HamshotParameter) extends Module {
  val io = IO(new RasIO)

  private val rasParam  = p.Branch.RetAddrStack
  private val rasHalf   = rasParam.Depth / 2
  private val rasEven   = Mem(rasHalf, UInt(32.W))
  private val rasOdd    = Mem(rasHalf, UInt(32.W))
  private val rasPtr    = RegInit(0.U(rasParam.PtrWidth.W))
  private val rasEmpty  = rasPtr === 0.U
  private val rasFull   = rasPtr(rasParam.PtrWidth - 1)
  private val rasTopIdx = (rasPtr - 1.U)(rasParam.IndexWidth - 1, 0)

  private def rasBankIdx(idx: UInt): UInt =
    if (rasParam.IndexWidth == 1) 0.U
    else idx(rasParam.IndexWidth - 1, 1)

  val rasTop = Mux(
    rasTopIdx(0),
    rasOdd.read(rasBankIdx(rasTopIdx)),
    rasEven.read(rasBankIdx(rasTopIdx)),
  )
  io.top   := rasTop
  io.empty := rasEmpty

  val push0 = io.update(0).valid && io.update(0).bits.isCall &&
    !rasFull
  val pop0 = io.update(0).valid && io.update(0).bits.isReturn &&
    !rasEmpty && !push0
  val rasPtr1 = Mux(
    push0,
    (rasPtr + 1.U)(rasParam.PtrWidth - 1, 0),
    Mux(pop0, (rasPtr - 1.U)(rasParam.PtrWidth - 1, 0), rasPtr),
  )
  val rasIdx0 = rasPtr(rasParam.IndexWidth - 1, 0)
  val empty1  = rasPtr1 === 0.U
  val full1   = rasPtr1(rasParam.PtrWidth - 1)
  val push1   = io.update(1).valid && io.update(1).bits.isCall && !full1
  val pop1    = io.update(1).valid && io.update(1).bits.isReturn &&
    !empty1 && !push1
  val rasPtr2 = Mux(
    push1,
    (rasPtr1 + 1.U)(rasParam.PtrWidth - 1, 0),
    Mux(pop1, (rasPtr1 - 1.U)(rasParam.PtrWidth - 1, 0), rasPtr1),
  )
  val rasIdx1     = rasPtr1(rasParam.IndexWidth - 1, 0)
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
    rasEven.write(rasEvenIdx, rasEvenData)
  }
  when(push0Odd || push1Odd) {
    rasOdd.write(rasOddIdx, rasOddData)
  }
  io.checkpoint(0) := rasPtr1
  io.checkpoint(1) := rasPtr2
  rasPtr           := Mux(io.recover.valid, io.recover.bits.rasPtr, rasPtr2)
}
