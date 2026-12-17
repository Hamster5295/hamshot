package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class MduReq(implicit p: HamshotParameter) extends Bundle {
  val op = UInt(3.W)
  val a  = UInt(p.XLEN.W)
  val b  = UInt(p.XLEN.W)
}

class MduResp(implicit p: HamshotParameter) extends Bundle {
  val result = UInt(p.XLEN.W)
}

class MduIO(implicit p: HamshotParameter) extends Bundle {
  val req           = Flipped(Decoupled(new MduReq))
  val mulReq        = Flipped(Decoupled(new MduReq))
  val resp          = Decoupled(new MduResp)
  val respSoon      = Output(Bool())
  val mulFastResult = Output(UInt(p.XLEN.W))
}

/**
  * Multi-cycle multiply/divide unit.
  *
  * Requests are accepted when `req.ready` (idle and no pending response).
  * Multiply results are returned after one cycle; divide/remainder operations
  * take 32 iteration cycles. `resp.valid` and `resp.bits.result` remain stable
  * until `resp.ready` is asserted, and no new request is accepted while a
  * response is pending.
  */
class Mdu(implicit p: HamshotParameter) extends Module {
  val io = IO(new MduIO)

  private val xlen = p.XLEN
  val busy         = RegInit(false.B)
  val count        = RegInit(0.U(log2Ceil(xlen).W))
  val remReg       = RegInit(0.U((xlen + 1).W))
  val quotReg      = RegInit(0.U(xlen.W))
  val divisorReg   = RegInit(0.U(xlen.W))
  val opReg        = RegInit(0.U(3.W))
  val negQReg      = RegInit(false.B)
  val negRReg      = RegInit(false.B)
  val respValid    = RegInit(false.B)
  val respData     = RegInit(0.U(xlen.W))
  val mulA         = RegInit(0.U(xlen.W))
  val mulB         = RegInit(0.U(xlen.W))
  val mulOp        = RegInit(0.U(3.W))

  io.req.ready        := !busy && !respValid
  io.mulReq.ready     := true.B
  io.resp.valid       := respValid
  io.resp.bits.result := respData

  when(io.mulReq.valid && io.mulReq.ready) {
    mulA  := io.mulReq.bits.a
    mulB  := io.mulReq.bits.b
    mulOp := io.mulReq.bits.op
  }

  val a  = io.req.bits.a
  val b  = io.req.bits.b
  val op = io.req.bits.op

  val prodSS      = (mulA.asSInt * mulB.asSInt)(2 * xlen - 1, 0)
  val mulLow      = prodSS(xlen - 1, 0).asUInt
  val mulHiSigned = prodSS(2 * xlen - 1, xlen).asUInt
  val aNeg        = mulA(xlen - 1)
  val bNeg        = mulB(xlen - 1)
  val corrSU      = Mux(bNeg, mulA, 0.U(xlen.W))
  val corrUU      = Mux(aNeg, mulB, 0.U(xlen.W)) +
    Mux(bNeg, mulA, 0.U(xlen.W))
  val mulHiSU = mulHiSigned + corrSU
  val mulHiUU = mulHiSigned + corrUU

  val mulResult = WireDefault(0.U(xlen.W))
  switch(mulOp) {
    is(0.U)(mulResult := mulLow)
    is(1.U)(mulResult := mulHiSigned)
    is(2.U)(mulResult := mulHiSU)
    is(3.U)(mulResult := mulHiUU)
  }

  io.mulFastResult := mulResult

  val isSigned  = !op(0)
  val isRem     = op(1)
  val negA      = isSigned && a(31)
  val negB      = isSigned && b(31)
  val absA      = Mux(negA, 0.U - a, a)
  val absB      = Mux(negB, 0.U - b, b)
  val divZero   = b === 0.U
  val minSigned = (BigInt(1) << (xlen - 1)).U(xlen.W)
  val allOnes   = ((BigInt(1) << xlen) - 1).U(xlen.W)
  val overflow  = isSigned && (a === minSigned) && (b === allOnes)
  io.respSoon :=
    (io.req.valid && io.req.ready && (op < 4.U || divZero || overflow)) ||
      (busy && count === (xlen - 1).U)

  when(io.resp.valid && io.resp.ready) {
    respValid := false.B
  }

  when(io.req.valid && io.req.ready) {
    when(op < 4.U) {
      respData  := mulResult
      respValid := true.B
    }.elsewhen(divZero) {
      respData  := Mux(isRem, a, allOnes)
      respValid := true.B
    }.elsewhen(overflow) {
      respData  := Mux(isRem, 0.U, minSigned)
      respValid := true.B
    }.otherwise {
      busy       := true.B
      count      := 0.U
      remReg     := 0.U
      quotReg    := absA
      divisorReg := absB
      opReg      := op
      negQReg    := isSigned && (negA =/= negB)
      negRReg    := isSigned && negA
    }
  }

  when(busy) {
    val trial     = Cat(remReg(xlen - 1, 0), quotReg(xlen - 1))
    val divisor33 = Cat(0.U(1.W), divisorReg)
    val ge        = trial >= divisor33
    val remNext   = Mux(ge, trial - divisor33, trial)
    val quotNext  = Cat(quotReg(xlen - 2, 0), ge)

    when(count === (xlen - 1).U) {
      val qFinal = Mux(negQReg, 0.U - quotNext, quotNext)
      val rFinal =
        Mux(negRReg, 0.U - remNext(xlen - 1, 0), remNext(xlen - 1, 0))
      respData  := Mux(opReg(1), rFinal, qFinal)
      respValid := true.B
      busy      := false.B
    }.otherwise {
      count   := count + 1.U
      remReg  := remNext
      quotReg := quotNext
    }
  }
}
