package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class FetchOutputQueueIO(implicit p: HamshotParameter) extends Bundle {
  val flush    = Input(Bool())
  val enqValid = Input(Vec(2, Bool()))
  val enqBits  = Input(Vec(2, new FetchInst))
  val space    = Output(Vec(2, Bool()))
  val out      = Vec(2, Decoupled(new FetchInst))
}

/** Four-entry fetch output queue feeding the frontend dispatch slots. */
class FetchOutputQueue(implicit p: HamshotParameter) extends Module {
  val io = IO(new FetchOutputQueueIO)

  private val outQueue = Reg(Vec(4, new FetchInst))
  private val outHead  = RegInit(0.U(2.W))
  private val outTail  = RegInit(0.U(2.W))
  private val outCount = RegInit(0.U(3.W))

  io.space(0) := outCount =/= 4.U
  io.space(1) := outCount <= 2.U

  val out1Head = (outHead + 1.U)(1, 0)
  io.out(0).bits  := outQueue(outHead)
  io.out(1).bits  := outQueue(out1Head)
  io.out(0).valid := !io.flush && outCount =/= 0.U
  io.out(1).valid := !io.flush && outCount > 1.U

  val outPop0     = io.out(0).valid && io.out(0).ready
  val outPop1     = outPop0 && io.out(1).valid && io.out(1).ready
  val outPopCount =
    Mux(outPop1, 2.U(3.W), Mux(outPop0, 1.U(3.W), 0.U(3.W)))
  val enqCount = io.enqValid(0).asUInt +& io.enqValid(1).asUInt

  when(io.flush) {
    outHead  := 0.U
    outTail  := 0.U
    outCount := 0.U
  }.otherwise {
    when(io.enqValid(0))(outQueue(outTail) := io.enqBits(0))
    when(io.enqValid(1)) {
      outQueue((outTail + 1.U)(1, 0)) := io.enqBits(1)
    }
    outTail  := (outTail + enqCount)(1, 0)
    outHead  := (outHead + outPopCount)(1, 0)
    outCount := outCount + Cat(0.U(1.W), enqCount) - outPopCount
  }
}
