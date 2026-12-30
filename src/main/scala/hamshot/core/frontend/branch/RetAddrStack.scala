package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class RetAddrStackIO(implicit p: HamshotParameters[_]) extends Bundle {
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
class RetAddrStack(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new RetAddrStackIO)

  private val param   = p.Branch.RetAddrStack
  private val half    = param.Depth / 2
  private val memEven = Mem(half, UInt(32.W))
  private val memOdd  = Mem(half, UInt(32.W))
  private val ptr     = RegInit(0.U(param.PtrWidth.W))
  private val empty   = ptr === 0.U
  private val full    = ptr(param.PtrWidth - 1)
  private val topIdx  = (ptr - 1.U)(param.IndexWidth - 1, 0)

  private def bankIdx(idx: UInt): UInt =
    if (param.IndexWidth == 1) 0.U
    else idx(param.IndexWidth - 1, 1)

  val evenRead = memEven.read(bankIdx(topIdx))
  val oddRead  = memOdd.read(bankIdx(topIdx))
  val topRaw   = Mux(topIdx(0), oddRead, evenRead)
  io.top   := topRaw
  io.empty := empty

  val push0 = io.update(0).valid && io.update(0).bits.isCall &&
    !full
  val pop0 = io.update(0).valid && io.update(0).bits.isReturn &&
    !empty && !push0
  val ptr1 = Mux(
    push0,
    (ptr + 1.U)(param.PtrWidth - 1, 0),
    Mux(pop0, (ptr - 1.U)(param.PtrWidth - 1, 0), ptr),
  )
  val idx0   = ptr(param.IndexWidth - 1, 0)
  val empty1 = ptr1 === 0.U
  val full1  = ptr1(param.PtrWidth - 1)
  val push1  = io.update(1).valid && io.update(1).bits.isCall && !full1
  val pop1   = io.update(1).valid && io.update(1).bits.isReturn &&
    !empty1 && !push1
  val ptr2 = Mux(
    push1,
    (ptr1 + 1.U)(param.PtrWidth - 1, 0),
    Mux(pop1, (ptr1 - 1.U)(param.PtrWidth - 1, 0), ptr1),
  )
  val idx1      = ptr1(param.IndexWidth - 1, 0)
  val push0Even = push0 && !idx0(0)
  val push0Odd  = push0 && idx0(0)
  val push1Even = push1 && !idx1(0)
  val push1Odd  = push1 && idx1(0)
  val evenIdx   = Mux(push0Even, bankIdx(idx0), bankIdx(idx1))
  val evenData  = Mux(
    push0Even,
    io.update(0).bits.retAddr,
    io.update(1).bits.retAddr,
  )
  val oddIdx  = Mux(push0Odd, bankIdx(idx0), bankIdx(idx1))
  val oddData = Mux(
    push0Odd,
    io.update(0).bits.retAddr,
    io.update(1).bits.retAddr,
  )
  if (!p.UseSram) {
    when(push0Even || push1Even) {
      memEven.write(evenIdx, evenData)
    }
    when(push0Odd || push1Odd) {
      memOdd.write(oddIdx, oddData)
    }
  } else {
    // Register the bank write port in ASIC SRAM mode and forward the pending
    // entry on top reads so the response-to-RAS-write path is pipelined.
    val bankW       = math.max(1, param.IndexWidth - 1)
    val evenWrValid = RegInit(false.B)
    val evenWrIdx   = RegInit(0.U(bankW.W))
    val evenWrData  = RegInit(0.U(32.W))
    val oddWrValid  = RegInit(false.B)
    val oddWrIdx    = RegInit(0.U(bankW.W))
    val oddWrData   = RegInit(0.U(32.W))
    val pushEven    = push0Even || push1Even
    val pushOdd     = push0Odd || push1Odd
    evenWrValid := pushEven
    when(pushEven) {
      evenWrIdx  := evenIdx
      evenWrData := evenData
    }
    oddWrValid := pushOdd
    when(pushOdd) {
      oddWrIdx  := oddIdx
      oddWrData := oddData
    }
    when(evenWrValid) {
      memEven.write(evenWrIdx, evenWrData)
    }
    when(oddWrValid) {
      memOdd.write(oddWrIdx, oddWrData)
    }
    val evenTopIdx  = bankIdx(topIdx)
    val oddTopIdx   = bankIdx(topIdx)
    val evenForward = evenWrValid && evenWrIdx === evenTopIdx
    val oddForward  = oddWrValid && oddWrIdx === oddTopIdx
    io.top := Mux(
      topIdx(0),
      Mux(oddForward, oddWrData, oddRead),
      Mux(evenForward, evenWrData, evenRead),
    )
  }
  io.checkpoint(0) := ptr1
  io.checkpoint(1) := ptr2
  ptr              := Mux(io.recover.valid, io.recover.bits.rasPtr, ptr2)
}
