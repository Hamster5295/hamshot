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
  val flush = Input(Bool())
  val req   = Flipped(Decoupled(new MduReq))
  val resp  = Decoupled(new MduResp)
}

/**
  * Two-stage multiply and iterative divide unit.
  *
  * Multiply splits each 32-bit operand into signed-high/unsigned-low 16-bit
  * halves. Four 16x16 products are registered on request acceptance, then the
  * 64-bit signed product and high-half corrections are formed in the second
  * stage. This keeps each combinational path short and avoids routing a
  * combinational 32x32 DSP cascade into writeback.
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

  val mulOp   = RegInit(0.U(3.W))
  val mulResp = RegInit(false.B)
  val mulA    = RegInit(0.U(xlen.W))
  val mulB    = RegInit(0.U(xlen.W))
  val pLL     = RegInit(0.U(32.W))
  val pLH     = RegInit(0.S(33.W))
  val pHL     = RegInit(0.S(33.W))
  val pHH     = RegInit(0.S(32.W))

  io.req.ready := !busy && !respValid && !io.flush
  // Multiply result is formed combinationally from the registered partial
  // products; the response is valid in the cycle after request acceptance.
  val mulResult   = WireDefault(0.U(xlen.W))
  val ll64        = Cat(0.U(32.W), pLL)
  val lh64        = pLH.pad(64).asUInt
  val hl64        = pHL.pad(64).asUInt
  val hh64        = pHH.pad(64).asUInt
  val prodSS      = ll64 + ((lh64 + hl64) << 16) + (hh64 << 32)
  val mulLow      = prodSS(31, 0)
  val mulHiSigned = prodSS(63, 32)
  val aNeg        = mulA(xlen - 1)
  val bNeg        = mulB(xlen - 1)
  val mulHiSU     = mulHiSigned + Mux(bNeg, mulA, 0.U(xlen.W))
  val mulHiUU     = mulHiSigned +
    Mux(aNeg, mulB, 0.U(xlen.W)) + Mux(bNeg, mulA, 0.U(xlen.W))
  switch(mulOp) {
    is(0.U)(mulResult := mulLow)
    is(1.U)(mulResult := mulHiSigned)
    is(2.U)(mulResult := mulHiSU)
    is(3.U)(mulResult := mulHiUU)
  }
  io.resp.valid       := respValid
  io.resp.bits.result := Mux(mulResp, mulResult, respData)

  val a  = io.req.bits.a
  val b  = io.req.bits.b
  val op = io.req.bits.op

  val aLowS  = Cat(0.U(1.W), a(15, 0)).asSInt
  val aHighS = a(31, 16).asSInt
  val bLowS  = Cat(0.U(1.W), b(15, 0)).asSInt
  val bHighS = b(31, 16).asSInt

  val llNow = (aLowS * bLowS).asUInt(31, 0)
  val lhNow = (aHighS * bLowS).asSInt
  val hlNow = (bHighS * aLowS).asSInt
  val hhNow = (aHighS * bHighS).asSInt

  when(io.flush) {
    busy      := false.B
    mulResp   := false.B
    respValid := false.B
  }.otherwise {
    when(io.resp.valid && io.resp.ready) {
      respValid := false.B
      mulResp   := false.B
    }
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

  when(!io.flush && io.req.valid && io.req.ready) {
    when(op < 4.U) {
      mulResp   := true.B
      respValid := true.B
      mulOp     := op
      mulA      := a
      mulB      := b
      pLL       := llNow
      pLH       := lhNow
      pHL       := hlNow
      pHH       := hhNow
    }.elsewhen(divZero) {
      respData  := Mux(isRem, a, allOnes)
      respValid := true.B
    }.elsewhen(overflow) {
      respData  := Mux(isRem, 0.U, minSigned)
      respValid := true.B
    }.otherwise {
      busy       := true.B
      mulResp    := false.B
      count      := 0.U
      remReg     := 0.U
      quotReg    := absA
      divisorReg := absB
      opReg      := op
      negQReg    := isSigned && (negA =/= negB)
      negRReg    := isSigned && negA
    }
  }

  when(!io.flush && busy) {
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
