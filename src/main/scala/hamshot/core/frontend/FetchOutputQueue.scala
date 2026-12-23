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

/** Eight-entry fetch output queue feeding the frontend dispatch slots. */
class FetchOutputQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new FetchOutputQueueIO)

  // Two parity banks keep the queue in LUTRAM with one read and one write per
  // bank; consecutive head entries always live in opposite banks.
  private val bankEven = Mem(4, new FetchInst)
  private val bankOdd  = Mem(4, new FetchInst)
  private val head     = RegInit(0.U(3.W))
  private val tail     = RegInit(0.U(3.W))
  private val count    = RegInit(0.U(4.W))

  io.space(0) := count =/= 8.U
  io.space(1) := count <= 6.U

  private val evenRdRow = (head(2, 1) + head(0).asUInt)(1, 0)
  private val oddRdRow  = head(2, 1)
  private val evenData  = bankEven.read(evenRdRow)
  private val oddData   = bankOdd.read(oddRdRow)

  io.out(0).bits  := Mux(head(0), oddData, evenData)
  io.out(1).bits  := Mux(head(0), evenData, oddData)
  io.out(0).valid := !io.flush && count =/= 0.U
  io.out(1).valid := !io.flush && count > 1.U

  val pop0     = io.out(0).valid && io.out(0).ready
  val pop1     = pop0 && io.out(1).valid && io.out(1).ready
  val popCount =
    Mux(pop1, 2.U(4.W), Mux(pop0, 1.U(4.W), 0.U(4.W)))
  val enqCount = io.enqValid(0).asUInt +& io.enqValid(1).asUInt

  private val tail1      = (tail + 1.U)(2, 0)
  private val evenWe     = Mux(tail(0), io.enqValid(1), io.enqValid(0))
  private val oddWe      = Mux(tail(0), io.enqValid(0), io.enqValid(1))
  private val evenWrRow  = Mux(tail(0), tail1(2, 1), tail(2, 1))
  private val oddWrRow   = Mux(tail(0), tail(2, 1), tail1(2, 1))
  private val evenWrData = Mux(tail(0), io.enqBits(1), io.enqBits(0))
  private val oddWrData  = Mux(tail(0), io.enqBits(0), io.enqBits(1))

  when(io.flush) {
    head  := 0.U
    tail  := 0.U
    count := 0.U
  }.otherwise {
    when(evenWe) {
      bankEven.write(evenWrRow, evenWrData)
    }
    when(oddWe) {
      bankOdd.write(oddWrRow, oddWrData)
    }
    tail  := (tail + enqCount)(2, 0)
    head  := (head + popCount)(2, 0)
    count := count + Cat(0.U(1.W), enqCount) - popCount
  }
}
