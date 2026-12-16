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
  val req  = Flipped(Decoupled(new MduReq))
  val resp = Decoupled(new MduResp)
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
  val mulPending   = RegInit(false.B)
  val mulAReg      = RegInit(0.U(xlen.W))
  val mulBReg      = RegInit(0.U(xlen.W))
  val mulOpReg     = RegInit(0.U(3.W))

  io.req.ready        := !busy && !respValid && !mulPending
  io.resp.valid       := respValid
  io.resp.bits.result := respData

  val a  = io.req.bits.a
  val b  = io.req.bits.b
  val op = io.req.bits.op

  val prodUU = Cat(0.U(1.W), mulAReg) * Cat(0.U(1.W), mulBReg)
  val prodSS = mulAReg.asSInt * mulBReg.asSInt
  val prodSU = Cat(mulAReg(31), mulAReg).asSInt * Cat(0.U(1.W), mulBReg).asSInt

  val mulResult = WireDefault(0.U(xlen.W))
  switch(mulOpReg) {
    is(0.U)(mulResult := prodUU(xlen - 1, 0))
    is(1.U)(mulResult := prodSS(2 * xlen - 1, xlen).asUInt)
    is(2.U)(mulResult := prodSU(2 * xlen - 1, xlen).asUInt)
    is(3.U)(mulResult := prodUU(2 * xlen - 1, xlen))
  }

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

  when(io.resp.valid && io.resp.ready) {
    respValid := false.B
  }

  when(mulPending) {
    respData   := mulResult
    respValid  := true.B
    mulPending := false.B
  }

  when(io.req.valid && io.req.ready) {
    when(op < 4.U) {
      mulPending := true.B
      mulAReg    := a
      mulBReg    := b
      mulOpReg   := op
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
