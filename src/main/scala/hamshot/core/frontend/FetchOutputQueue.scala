package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class FetchOutputQueueIO(implicit p: HamshotParameters[_]) extends Bundle {
  val flush    = Input(Bool())
  val enqValid = Input(Vec(2, Bool()))
  val enqBits  = Input(Vec(2, new FetchInst))
  val space    = Output(Vec(2, Bool()))
  val out      = Vec(2, Decoupled(new FetchInst))
}

/** Four-entry fetch output queue feeding the frontend dispatch slots. */
class FetchOutputQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new FetchOutputQueueIO)

  private val queue = Reg(Vec(4, new FetchInst))
  private val head  = RegInit(0.U(2.W))
  private val tail  = RegInit(0.U(2.W))
  private val count = RegInit(0.U(3.W))

  io.space(0) := count =/= 4.U
  io.space(1) := count <= 2.U

  val head1 = (head + 1.U)(1, 0)
  io.out(0).bits  := queue(head)
  io.out(1).bits  := queue(head1)
  io.out(0).valid := !io.flush && count =/= 0.U
  io.out(1).valid := !io.flush && count > 1.U

  val pop0     = io.out(0).valid && io.out(0).ready
  val pop1     = pop0 && io.out(1).valid && io.out(1).ready
  val popCount =
    Mux(pop1, 2.U(3.W), Mux(pop0, 1.U(3.W), 0.U(3.W)))
  val enqCount = io.enqValid(0).asUInt +& io.enqValid(1).asUInt

  when(io.flush) {
    head  := 0.U
    tail  := 0.U
    count := 0.U
  }.otherwise {
    when(io.enqValid(0))(queue(tail) := io.enqBits(0))
    when(io.enqValid(1)) {
      queue((tail + 1.U)(1, 0)) := io.enqBits(1)
    }
    tail  := (tail + enqCount)(1, 0)
    head  := (head + popCount)(1, 0)
    count := count + Cat(0.U(1.W), enqCount) - popCount
  }
}
