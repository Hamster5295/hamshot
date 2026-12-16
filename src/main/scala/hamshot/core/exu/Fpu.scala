package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.FpOp
import harith.fp._

class FpuReq extends Bundle {
  val op   = FpOp()
  val src1 = UInt(32.W)
  val src2 = UInt(32.W)
  val src3 = UInt(32.W)
  val rm   = UInt(3.W)
}

class FpuResp extends Bundle {
  val result = UInt(32.W)
  val fflags = UInt(5.W)
}

class FpuIO extends Bundle {
  val req   = Flipped(Decoupled(new FpuReq))
  val resp  = Decoupled(new FpuResp)
  val flush = Input(Bool())
}

/**
  * Single-precision RISC-V F extension execution unit.
  *
  * Only one operation is kept in flight at a time. Multiply uses a
  * configurable harith pipeline, and divide/square root use harith's iterative
  * handshaked units. Add/sub and FMA use local correctly rounded helpers
  * ([[FpAlu]]) to avoid the rounding limitations of the generic harith add/FMA
  * wrappers. The response holds result and the five IEEE exception flags.
  */
class Fpu(implicit p: HamshotParameter) extends Module {
  val io = IO(new FpuIO)

  private val fmt          = FpFormat.Fp32
  private val policy       = FpPolicy()
  private val signMask     = "h80000000".U(32.W)
  private val canonicalNaN = "h7fc00000".U(32.W)

  private def isSNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && !bits(22) && bits(21, 0) =/= 0.U

  val mulUnit = Module(
    new FpPipelinedMul(fmt, fmt, fmt, p.Fpu.MulStages, policy),
  )
  val divUnit  = Module(new FpRestoringDiv(fmt, fmt, fmt, policy))
  val sqrtUnit = Module(new FpRestoringSqrt(fmt, fmt, policy))

  val sIdle = 0.U(2.W)
  val sWait = 1.U(2.W)
  val sDiv  = 2.U(2.W)
  val sSqrt = 3.U(2.W)
  val state = RegInit(sIdle)

  val opReg   = RegInit(0.U.asTypeOf(FpOp()))
  val src1Reg = RegInit(0.U(32.W))
  val src2Reg = RegInit(0.U(32.W))
  val src3Reg = RegInit(0.U(32.W))
  val rmReg   = RegInit(0.U(3.W))
  val cnt     = RegInit(0.U(8.W))

  val respValidReg = RegInit(false.B)
  val respDataReg  = RegInit(0.U(32.W))
  val respFlagsReg = RegInit(0.U(5.W))

  val fmaNegA = opReg === FpOp.fnmsub || opReg === FpOp.fnmadd
  val fmaNegC = opReg === FpOp.fmsub || opReg === FpOp.fnmadd

  mulUnit.io.src1 := src1Reg
  mulUnit.io.src2 := src2Reg
  mulUnit.io.rm   := rmReg

  val addResult = FpAlu.addSub(src1Reg, src2Reg, opReg === FpOp.sub, rmReg)
  val fmaA      = Mux(fmaNegA, src1Reg ^ signMask, src1Reg)
  val fmaC      = Mux(fmaNegC, src3Reg ^ signMask, src3Reg)
  val fmaResult = FpAlu.fma(fmaA, src2Reg, fmaC, rmReg)

  def isFmaOp(op: FpOp.Type): Bool =
    op === FpOp.fmadd || op === FpOp.fmsub ||
      op === FpOp.fnmsub || op === FpOp.fnmadd

  val reqOp      = io.req.bits.op
  val childReady = Mux(
    reqOp === FpOp.div,
    divUnit.io.in.ready,
    Mux(reqOp === FpOp.sqrt, sqrtUnit.io.in.ready, true.B),
  )
  io.req.ready := state === sIdle && !respValidReg && !io.flush && childReady
  val reqFire = io.req.valid && io.req.ready

  divUnit.io.in.valid     := reqFire && reqOp === FpOp.div
  divUnit.io.in.bits.src1 := io.req.bits.src1
  divUnit.io.in.bits.src2 := io.req.bits.src2
  divUnit.io.in.bits.rm   := io.req.bits.rm
  divUnit.io.flush        := io.flush

  sqrtUnit.io.in.valid    := reqFire && reqOp === FpOp.sqrt
  sqrtUnit.io.in.bits.src := io.req.bits.src1
  sqrtUnit.io.in.bits.rm  := io.req.bits.rm
  sqrtUnit.io.flush       := io.flush

  // --- custom combinational operations ---
  val b1    = src1Reg
  val b2    = src2Reg
  val sgn1  = b1(31)
  val sgn2  = b2(31)
  val exp1  = b1(30, 23)
  val exp2  = b2(30, 23)
  val frac1 = b1(22, 0)
  val frac2 = b2(22, 0)
  val nan1  = exp1 === 255.U && frac1 =/= 0.U
  val nan2  = exp2 === 255.U && frac2 =/= 0.U
  val inf1  = exp1 === 255.U && frac1 === 0.U
  val inf2  = exp2 === 255.U && frac2 === 0.U
  val zero1 = exp1 === 0.U && frac1 === 0.U
  val zero2 = exp2 === 0.U && frac2 === 0.U
  val snan1 = nan1 && !frac1(22)
  val snan2 = nan2 && !frac2(22)

  val oneNaN = nan1 =/= nan2
  val mag1   = b1(30, 0)
  val mag2   = b2(30, 0)
  val magLt  = Mux(
    sgn1 =/= sgn2,
    sgn1,
    Mux(!sgn1, mag1 < mag2, mag1 > mag2),
  )
  val bothZero    = zero1 && zero2
  val valuesEqual = Mux(
    bothZero,
    true.B,
    !nan1 && !nan2 && sgn1 === sgn2 && mag1 === mag2,
  )
  val lessThan = !nan1 && !nan2 && !bothZero && magLt

  val fminmaxResult = WireDefault(canonicalNaN)
  when(!nan1 && !nan2) {
    when(bothZero) {
      val minSign = sgn1 || sgn2
      val maxSign = sgn1 && sgn2
      fminmaxResult := Cat(
        Mux(opReg === FpOp.min, minSign, maxSign),
        0.U(31.W),
      )
    }.elsewhen(opReg === FpOp.min) {
      fminmaxResult := Mux(lessThan, b1, b2)
    }.otherwise {
      fminmaxResult := Mux(lessThan, b2, b1)
    }
  }.elsewhen(oneNaN) {
    fminmaxResult := Mux(nan1, b2, b1)
  }
  val fminmaxNV = snan1 || snan2

  val compareResult = WireDefault(0.U(32.W))
  val compareNV     = WireDefault(false.B)
  when(opReg === FpOp.eq) {
    compareResult := Mux(valuesEqual, 1.U, 0.U)
    compareNV     := snan1 || snan2
  }.elsewhen(opReg === FpOp.lt) {
    compareResult := Mux(lessThan, 1.U, 0.U)
    compareNV     := nan1 || nan2
  }.otherwise {
    compareResult := Mux(lessThan || valuesEqual, 1.U, 0.U)
    compareNV     := nan1 || nan2
  }

  val fclassMask = WireDefault(0.U(32.W))
  when(!nan1) {
    when(inf1) {
      fclassMask := Mux(sgn1, 1.U << 0, 1.U << 7)
    }.elsewhen(zero1) {
      fclassMask := Mux(sgn1, 1.U << 3, 1.U << 4)
    }.elsewhen(exp1 === 0.U) {
      fclassMask := Mux(sgn1, 1.U << 2, 1.U << 5)
    }.otherwise {
      fclassMask := Mux(sgn1, 1.U << 1, 1.U << 6)
    }
  }.otherwise {
    fclassMask := Mux(snan1, 1.U << 8, 1.U << 9)
  }

  def fpToInt(bits: UInt, unsigned: Boolean, rm: UInt): (UInt, UInt) = {
    val sign     = bits(31)
    val expField = bits(30, 23)
    val frac     = bits(22, 0)
    val isNaN    = expField === 255.U && frac =/= 0.U
    val isInf    = expField === 255.U && frac === 0.U
    val mant     = Mux(
      expField === 0.U,
      Cat(0.U(1.W), frac),
      Cat(1.U(1.W), frac),
    )
    val e = Mux(
      expField === 0.U,
      (-126).S(10.W),
      expField.pad(10).asSInt - 127.S(10.W),
    )

    val rightSh      = Mux(e < 23.S(10.W), (23.S(10.W) - e).asUInt, 0.U)
    val rightClamped = Mux(rightSh > 24.U, 24.U, rightSh)
    val intPartSmall = (mant >> rightClamped)(23, 0)
    val guardSmall   = Mux(
      rightSh === 0.U || rightSh > 24.U,
      false.B,
      (mant >> (rightSh - 1.U))(0),
    )
    val stickySmall = Mux(
      rightSh === 0.U,
      false.B,
      Mux(
        rightSh > 24.U,
        mant =/= 0.U,
        (mant & ((1.U(32.W) << (rightSh - 1.U)) - 1.U)) =/= 0.U,
      ),
    )

    val leftAmt     = Mux(e >= 23.S(10.W), (e - 23.S(10.W)).asUInt, 0.U)
    val leftShifted = (mant.pad(64) << leftAmt)(63, 0)
    val magWide     = Mux(
      e >= 23.S(10.W),
      Mux(e >= 32.S(10.W), 0.U(64.W), leftShifted),
      intPartSmall.pad(64),
    )
    val anyLost  = guardSmall || stickySmall
    val lsb      = magWide(0)
    val roundInc = MuxLookup(rm, false.B)(
      Seq(
        0.U -> (guardSmall && (stickySmall || lsb)),
        1.U -> false.B,
        2.U -> (anyLost && sign),
        3.U -> (anyLost && !sign),
        4.U -> guardSmall,
      ),
    )
    val roundedMag  = magWide + roundInc
    val expTooLarge = e >= 32.S(10.W)
    val outOfRange  = expTooLarge || Mux(
      unsigned.B,
      (sign && roundedMag =/= 0.U) || roundedMag > "hffffffff".U(64.W),
      Mux(
        sign,
        roundedMag > "h80000000".U(64.W),
        roundedMag > "h7fffffff".U(64.W),
      ),
    )
    val invalid     = isNaN || isInf || outOfRange
    val maxVal      = Mux(unsigned.B, "hffffffff".U, "h7fffffff".U)
    val minVal      = Mux(unsigned.B, "h00000000".U, "h80000000".U)
    val overflowVal = Mux(sign, minVal, maxVal)
    val mag32       = roundedMag(31, 0)
    val signedVal   = Mux(sign, 0.U(32.W) - mag32, mag32)
    val normalVal   = Mux(unsigned.B, Mux(sign, 0.U, mag32), signedVal)
    val result      = Mux(
      isNaN,
      maxVal,
      Mux(isInf, overflowVal, Mux(outOfRange, overflowVal, normalVal)),
    )
    val nx = !invalid && (e < 23.S(10.W)) && anyLost
    val nv = invalid
    (result, Cat(nv, false.B, false.B, false.B, nx))
  }

  def intToFp(bits: UInt, unsigned: Boolean, rm: UInt): (UInt, UInt) = {
    val sign       = !unsigned.B && bits(31)
    val wideSigned = Cat(bits(31), bits).asSInt
    val mag        = Mux(
      unsigned.B,
      Cat(0.U(1.W), bits),
      Mux(bits(31), (-wideSigned).asUInt, Cat(0.U(1.W), bits)),
    )
    val isZero    = mag === 0.U
    val p         = (32.U(6.W) - PriorityEncoder(Reverse(mag)))(5, 0)
    val shR       = Mux(p > 23.U, p - 23.U, 0.U)
    val shL       = Mux(p < 23.U, 23.U - p, 0.U)
    val mantSmall = (mag << shL)(23, 0)
    val mantLarge = (mag >> shR)(23, 0)
    val mantRaw   = Mux(p > 23.U, mantLarge, mantSmall)
    val guard     = Mux(
      p > 23.U,
      Mux(shR === 0.U, false.B, (mag >> (shR - 1.U))(0)),
      false.B,
    )
    val sticky = Mux(
      p > 23.U,
      Mux(
        shR <= 1.U,
        false.B,
        (mag & ((1.U(33.W) << (shR - 1.U)) - 1.U)) =/= 0.U,
      ),
      false.B,
    )
    val anyLost  = guard || sticky
    val lsb      = mantRaw(0)
    val roundInc = MuxLookup(rm, false.B)(
      Seq(
        0.U -> (guard && (sticky || lsb)),
        1.U -> false.B,
        2.U -> (anyLost && sign),
        3.U -> (anyLost && !sign),
        4.U -> guard,
      ),
    )
    val mantWide = Cat(0.U(1.W), mantRaw) + roundInc
    val carry    = mantWide(24)
    val mantNorm = Mux(carry, (mantWide >> 1)(23, 0), mantWide(23, 0))
    val expFinal = Mux(carry, p + 1.U, p)
    val expWide  = expFinal.pad(8) + 127.U(8.W)
    val expField = expWide(7, 0)
    val result   = Mux(
      isZero,
      Cat(sign, 0.U(31.W)),
      Cat(sign, expField, mantNorm(22, 0)),
    )
    val nx = anyLost
    (result, Cat(false.B, false.B, false.B, false.B, nx))
  }

  val miscResult = WireDefault(0.U(32.W))
  val miscFlags  = WireDefault(0.U(5.W))

  switch(opReg) {
    is(FpOp.sgnj) {
      miscResult := Cat(b2(31), b1(30, 0))
    }
    is(FpOp.sgnjn) {
      miscResult := Cat(!b2(31), b1(30, 0))
    }
    is(FpOp.sgnjx) {
      miscResult := Cat(b1(31) ^ b2(31), b1(30, 0))
    }
    is(FpOp.min, FpOp.max) {
      miscResult := fminmaxResult
      miscFlags  := Cat(fminmaxNV, 0.U(4.W))
    }
    is(FpOp.eq, FpOp.lt, FpOp.le) {
      miscResult := compareResult
      miscFlags  := Cat(compareNV, 0.U(4.W))
    }
    is(FpOp.fclass) {
      miscResult := fclassMask
    }
    is(FpOp.fmvXW) {
      miscResult := b1
    }
    is(FpOp.fmvWX) {
      miscResult := b1
    }
    is(FpOp.fcvtW) {
      val (r, f) = fpToInt(b1, false, rmReg)
      miscResult := r
      miscFlags  := f
    }
    is(FpOp.fcvtWU) {
      val (r, f) = fpToInt(b1, true, rmReg)
      miscResult := r
      miscFlags  := f
    }
    is(FpOp.fcvtSW) {
      val (r, f) = intToFp(b1, false, rmReg)
      miscResult := r
      miscFlags  := f
    }
    is(FpOp.fcvtSWU) {
      val (r, f) = intToFp(b1, true, rmReg)
      miscResult := r
      miscFlags  := f
    }
  }

  val fixedResult = WireDefault(miscResult)
  val fixedFlags  = WireDefault(miscFlags)
  switch(opReg) {
    is(FpOp.add, FpOp.sub) {
      fixedResult := addResult._1
      fixedFlags  := addResult._2
    }
    is(FpOp.mul) {
      fixedResult := mulUnit.io.output
      val mulNV = mulUnit.io.fflags.nv || isSNaN(src1Reg) || isSNaN(src2Reg)
      val mulNX = mulUnit.io.fflags.nx || mulUnit.io.fflags.of
      fixedFlags := Cat(
        mulNV,
        mulUnit.io.fflags.dz,
        mulUnit.io.fflags.of,
        mulUnit.io.fflags.uf,
        mulNX,
      )
    }
    is(FpOp.fmadd, FpOp.fmsub, FpOp.fnmsub, FpOp.fnmadd) {
      fixedResult := fmaResult._1
      fixedFlags  := fmaResult._2
    }
  }

  io.resp.valid       := respValidReg
  io.resp.bits.result := respDataReg
  io.resp.bits.fflags := respFlagsReg

  when(io.flush) {
    state        := sIdle
    respValidReg := false.B
  }.otherwise {
    when(io.resp.valid && io.resp.ready) {
      respValidReg := false.B
    }
    when(reqFire) {
      opReg   := io.req.bits.op
      src1Reg := io.req.bits.src1
      src2Reg := io.req.bits.src2
      src3Reg := io.req.bits.src3
      rmReg   := io.req.bits.rm
      when(reqOp === FpOp.div) {
        state := sDiv
      }.elsewhen(reqOp === FpOp.sqrt) {
        state := sSqrt
      }.otherwise {
        state := sWait
        cnt   := Mux(reqOp === FpOp.mul, p.Fpu.MulStages.U, 0.U)
      }
    }.elsewhen(state === sWait) {
      when(cnt === 0.U) {
        respValidReg := true.B
        respDataReg  := fixedResult
        respFlagsReg := fixedFlags
        state        := sIdle
      }.otherwise {
        cnt := cnt - 1.U
      }
    }.elsewhen(state === sDiv && divUnit.io.out.valid) {
      val aNan  = src1Reg(30, 23) === 255.U && src1Reg(22, 0) =/= 0.U
      val bNan  = src2Reg(30, 23) === 255.U && src2Reg(22, 0) =/= 0.U
      val aInf  = src1Reg(30, 23) === 255.U && src1Reg(22, 0) === 0.U
      val bInf  = src2Reg(30, 23) === 255.U && src2Reg(22, 0) === 0.U
      val aZero = src1Reg(30, 23) === 0.U && src1Reg(22, 0) === 0.U
      val bZero = src2Reg(30, 23) === 0.U && src2Reg(22, 0) === 0.U
      val divNV = isSNaN(src1Reg) || isSNaN(src2Reg) ||
        (!aNan && !bNan && ((aInf && bInf) || (aZero && bZero)))
      respValidReg := true.B
      respDataReg  := divUnit.io.out.bits.output
      val divDZ = divUnit.io.out.bits.fflags.dz && !aInf && !aNan
      val divNX = divUnit.io.out.bits.fflags.nx || divUnit.io.out.bits.fflags.of
      respFlagsReg := Cat(
        divNV,
        divDZ,
        divUnit.io.out.bits.fflags.of,
        divUnit.io.out.bits.fflags.uf,
        divNX,
      )
      state := sIdle
    }.elsewhen(state === sSqrt && sqrtUnit.io.out.valid) {
      val sqrtNV = sqrtUnit.io.out.bits.fflags.nv || isSNaN(src1Reg)
      respValidReg := true.B
      respDataReg  := sqrtUnit.io.out.bits.output
      val sqrtNX = sqrtUnit.io.out.bits.fflags.nx ||
        sqrtUnit.io.out.bits.fflags.of
      respFlagsReg := Cat(
        sqrtNV,
        sqrtUnit.io.out.bits.fflags.dz,
        sqrtUnit.io.out.bits.fflags.of,
        sqrtUnit.io.out.bits.fflags.uf,
        sqrtNX,
      )
      state := sIdle
    }
  }
}
