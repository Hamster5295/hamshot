package hamshot.cache

import chisel3._
import chisel3.util._

class L2ClientArbiterIO extends Bundle {
  val enable   = Input(Bool())
  val reqValid = Input(Vec(6, Bool()))
  val reqReady = Output(Vec(6, Bool()))
  val selIdx   = Output(UInt(3.W))
  val fire     = Output(Bool())
}

/** Round-robin request arbiter for the six L2 clients. */
class L2ClientArbiter extends Module {
  val io = IO(new L2ClientArbiterIO)

  private val rrPtr = RegInit(0.U(3.W))

  private def wrap6(raw: UInt): UInt =
    Mux(raw >= 6.U, raw - 6.U, raw)(2, 0)

  private val reqValid = VecInit((0 until 6).map(i => io.reqValid(i)))
  private val rrRot    =
    VecInit((0 until 6).map(off => reqValid(wrap6(rrPtr +& off.U))))
  private val selOff = PriorityEncoder(rrRot)
  private val selIdx = wrap6(rrPtr +& selOff)

  val anyValid = io.reqValid.asUInt.orR
  val fire     = io.enable && anyValid

  for (i <- 0 until 6) {
    io.reqReady(i) := io.enable && i.U === selIdx && anyValid
  }
  io.selIdx := selIdx
  io.fire   := fire

  when(fire) {
    rrPtr := Mux(selIdx === 5.U, 0.U, selIdx + 1.U)
  }
}
