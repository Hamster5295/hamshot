package hamshot.core.exu

import chisel3._
import chisel3.util._

/** Correctly rounded FP32 add/sub and FMA helpers used by [[Fpu]]. */
object FpAlu {
  private val EW = 16

  private val canonicalNaN = "h7fc00000".U(32.W)
  private val signMask     = "h80000000".U(32.W)

  def isNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && bits(22, 0) =/= 0.U

  def isSNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && !bits(22) && bits(21, 0) =/= 0.U

  def isInf(bits: UInt): Bool =
    bits(30, 23) === 255.U && bits(22, 0) === 0.U

  def isZero(bits: UInt): Bool =
    bits(30, 23) === 0.U && bits(22, 0) === 0.U

  private class Decoded extends Bundle {
    val sign = Bool()
    val sig  = UInt(24.W)
    val exp  = SInt(EW.W)
  }

  private def decode(bits: UInt): Decoded = {
    val d      = Wire(new Decoded)
    val expF   = bits(30, 23)
    val frac   = bits(22, 0)
    val zero   = expF === 0.U && frac === 0.U
    val sub    = expF === 0.U && frac =/= 0.U
    val pFrac  = (22.U(5.W) - PriorityEncoder(Reverse(frac)))(4, 0)
    val shift  = 23.U(5.W) - pFrac
    val frac24 = Cat(0.U(1.W), frac)
    val subSig = (frac24 << shift)(23, 0)

    d.sign := bits(31)
    d.sig  := Mux(
      sub,
      subSig,
      Mux(zero, 0.U, Cat(1.U(1.W), frac)),
    )
    val normExp = expF.pad(EW).asSInt - 127.S(EW.W)
    d.exp := Mux(
      sub,
      (-149).S(EW.W) + pFrac.pad(EW).asSInt,
      Mux(zero, 0.S(EW.W), normExp),
    )
    d
  }

  private def roundPack(
      sign:      Bool,
      mant:      UInt,
      exp:       SInt,
      extSticky: Bool,
      rm:        UInt,
  ): (UInt, UInt) = {
    val W      = mant.getWidth
    val manOut = 23
    val minExp = (-126).S(EW.W)
    val maxExp = 127.S(EW.W)
    val exp16  = exp.pad(EW).asSInt

    val p         = (W - 1).U(16.W) - PriorityEncoder(Reverse(mant)).pad(16)
    val eNorm     = exp16 + p.asSInt
    val subBranch = eNorm < minExp
    val eOut      = Mux(subBranch, minExp, eNorm)

    val shift  = eOut - manOut.S(EW.W) - exp16
    val tooFar = shift > W.S(EW.W)

    val leftAmt   = Mux(shift < 0.S, -shift, 0.S(EW.W))
    val leftClamp = Mux(leftAmt > manOut.S, manOut.S(EW.W), leftAmt)
    val lw        = log2Ceil(manOut + 2)
    val lAmt      = leftClamp.asUInt(lw - 1, 0)
    val qL        = mant << lAmt

    val rightS = Mux(
      tooFar,
      (W + 1).S(EW.W),
      Mux(shift > 0.S, shift, 0.S(EW.W)),
    )
    val rw    = log2Ceil(W + 3)
    val sAmt  = rightS.asUInt(rw - 1, 0)
    val qR    = mant >> sAmt
    val lower = mant & ((1.U(1.W) << sAmt) - 1.U)

    val guardBit  = (lower >> (sAmt - 1.U))(0)
    val belowMask = (1.U(1.W) << (sAmt - 1.U)) - 1.U
    val stickyBit = (lower & belowMask) =/= 0.U

    val qRaw   = Mux(shift <= 0.S, qL, qR)
    val guard  = Mux(shift <= 0.S, false.B, Mux(tooFar, false.B, guardBit))
    val sticky =
      Mux(shift <= 0.S, false.B, Mux(tooFar, mant =/= 0.U, stickyBit))

    val stickyEff = sticky || extSticky
    val inexact   = guard || stickyEff
    val lsb       = qRaw(0)
    val roundUp   = MuxLookup(rm, false.B)(
      Seq(
        0.U -> (guard && (stickyEff || lsb)),
        1.U -> false.B,
        2.U -> ((guard || stickyEff) && sign),
        3.U -> ((guard || stickyEff) && !sign),
        4.U -> guard,
      ),
    )
    val qRounded = qRaw + roundUp
    val qPad     = qRounded.pad(manOut + 2)

    val carryN  = qPad(manOut + 1)
    val qNormal = Mux(carryN, qPad >> 1, qPad)
    val eNormal = eOut + Mux(carryN, 1.S(EW.W), 0.S(EW.W))
    val ovf     = !subBranch && (eNormal > maxExp)

    val normalBits = Cat(
      sign,
      (eNormal + 127.S(EW.W)).asUInt(7, 0),
      qNormal(manOut - 1, 0),
    )

    val subBits = Mux(
      qPad(manOut),
      Cat(sign, 1.U(8.W), 0.U(23.W)),
      Cat(sign, 0.U(8.W), qPad(manOut - 1, 0)),
    )

    val infMag = "h7f800000".U(31.W)
    val maxMag = "h7f7fffff".U(31.W)
    val ovfMag = MuxLookup(rm, infMag)(
      Seq(
        1.U -> maxMag,
        2.U -> Mux(sign, infMag, maxMag),
        3.U -> Mux(sign, maxMag, infMag),
      ),
    )
    val ovfBits = Cat(sign, ovfMag)
    val bits    = Mux(
      qRounded === 0.U,
      Cat(sign, 0.U(31.W)),
      Mux(ovf, ovfBits, Mux(subBranch, subBits, normalBits)),
    )

    val uf    = subBranch && inexact && (!qPad(manOut) || !guard)
    val nx    = inexact || ovf
    val flags = Cat(false.B, false.B, ovf, uf, nx)
    (bits, flags)
  }

  private def alignSmall(
      sig:  UInt,
      diff: UInt,
  ): (UInt, Bool) = {
    val truncated = WireDefault(0.U(27.W))
    val sticky    = WireDefault(false.B)
    val ext       = (sig << 3)(26, 0)
    when(diff === 0.U) {
      truncated := ext
    }.elsewhen(diff >= 27.U) {
      sticky := sig =/= 0.U
    }.otherwise {
      val d      = diff(4, 0)
      val mask32 = (1.U(32.W) << d) - 1.U
      truncated := ext >> d
      sticky    := (ext & mask32(26, 0)) =/= 0.U
    }
    (truncated, sticky)
  }

  def addSub(
      aBits: UInt,
      bBits: UInt,
      isSub: Bool,
      rm:    UInt,
  ): (UInt, UInt) = {
    val a     = decode(aBits)
    val b     = decode(bBits)
    val signB = b.sign ^ isSub

    val nanA  = isNaN(aBits)
    val nanB  = isNaN(bBits)
    val snanA = isSNaN(aBits)
    val snanB = isSNaN(bBits)
    val infA  = isInf(aBits)
    val infB  = isInf(bBits)
    val zeroA = isZero(aBits)
    val zeroB = isZero(bBits)

    val magGreater = (a.exp > b.exp) ||
      (a.exp === b.exp && a.sig >= b.sig)
    val equalMag = a.exp === b.exp && a.sig === b.sig

    val bigSig   = Mux(magGreater, a.sig, b.sig)
    val bigExp   = Mux(magGreater, a.exp, b.exp)
    val bigSign  = Mux(magGreater, a.sign, signB)
    val smallSig = Mux(magGreater, b.sig, a.sig)
    val smallExp = Mux(magGreater, b.exp, a.exp)

    val expDiff                   = (bigExp - smallExp).asUInt
    val (smallTrunc, smallSticky) = alignSmall(smallSig, expDiff)

    val bigExt   = (bigSig << 3)(26, 0)
    val sumWide  = bigExt.pad(28) + smallTrunc.pad(28)
    val diffWide = bigExt.pad(28) - smallTrunc.pad(28)
    val sameSign = a.sign === signB

    val carry     = sumWide(27)
    val sumMant   = Mux(carry, sumWide(27, 1), sumWide(26, 0))
    val sumSticky = smallSticky || (carry && sumWide(0))
    val diffMant  = Mux(
      smallSticky,
      diffWide(26, 0) - 1.U,
      diffWide(26, 0),
    )
    val mant = Mux(sameSign, sumMant, diffMant)
    val expW = bigExp - 26.S(EW.W) +
      Mux(sameSign && carry, 1.S(EW.W), 0.S(EW.W))
    val sticky  = Mux(sameSign, sumSticky, smallSticky)
    val resSign = bigSign

    val (roundedBits, roundedFlags) =
      roundPack(resSign, mant, expW, sticky, rm)

    val exactZeroOpposite = !sameSign && equalMag
    val zeroSign          = Mux(a.sign === signB, a.sign, rm === 2.U)

    val result = WireDefault(0.U(32.W))
    val flags  = WireDefault(0.U(5.W))
    val bMag   = Cat(signB, bBits(30, 0))

    when(nanA || nanB) {
      result := canonicalNaN
      flags  := Cat(snanA || snanB, 0.U(4.W))
    }.elsewhen(infA && infB && a.sign =/= signB) {
      result := canonicalNaN
      flags  := "h10".U(5.W)
    }.elsewhen(infA) {
      result := Cat(a.sign, "h7f800000".U(31.W))
    }.elsewhen(infB) {
      result := Cat(signB, "h7f800000".U(31.W))
    }.elsewhen(zeroA && zeroB) {
      result := Cat(zeroSign, 0.U(31.W))
    }.elsewhen(zeroA) {
      result := bMag
    }.elsewhen(zeroB) {
      result := aBits
    }.elsewhen(exactZeroOpposite) {
      result := Cat(
        Mux(a.sign === signB, a.sign, rm === 2.U),
        0.U(31.W),
      )
    }.otherwise {
      result := roundedBits
      flags  := roundedFlags
    }
    (result, flags)
  }

  private def alignFmaTerm(
      sig:   UInt,
      p:     UInt,
      delta: SInt,
  ): (UInt, Bool) = {
    val keep  = 64
    val shift = keep.S(EW.W) - delta - p.pad(EW).asSInt
    val out   = WireDefault(0.U((keep + 1).W))
    val st    = WireDefault(false.B)
    when(shift >= 0.S) {
      val amt = shift.asUInt(7, 0)
      out := (sig.pad(keep + 1) << amt)(keep, 0)
    }.otherwise {
      val amt = (-shift).asUInt
      when(amt >= (keep + 1).U) {
        out := 0.U
        st  := sig =/= 0.U
      }.otherwise {
        val a    = amt(6, 0)
        val mask = (1.U(1.W) << a) - 1.U
        out := sig.pad(keep + 1) >> a
        st  := (sig.pad(keep + 1) & mask) =/= 0.U
      }
    }
    (out, st)
  }

  def fma(
      aBits: UInt,
      bBits: UInt,
      cBits: UInt,
      rm:    UInt,
  ): (UInt, UInt) = {
    val a = decode(aBits)
    val b = decode(bBits)
    val c = decode(cBits)

    val nanA  = isNaN(aBits)
    val nanB  = isNaN(bBits)
    val nanC  = isNaN(cBits)
    val snanA = isSNaN(aBits)
    val snanB = isSNaN(bBits)
    val snanC = isSNaN(cBits)
    val infA  = isInf(aBits)
    val infB  = isInf(bBits)
    val infC  = isInf(cBits)
    val zeroA = isZero(aBits)
    val zeroB = isZero(bBits)
    val zeroC = isZero(cBits)

    val signP = a.sign ^ b.sign
    val signC = c.sign

    val prodInvalid = (infA && zeroB) || (zeroA && infB)
    val prodInf     = !nanA && !nanB && (infA || infB) && !zeroA && !zeroB
    val infMinus    = prodInf && infC && signP =/= signC
    val nanCase     = nanA || nanB || nanC || prodInvalid || infMinus
    val nvCase      = snanA || snanB || snanC || prodInvalid || infMinus
    val infCase     = !nanCase && (prodInf || infC)
    val infSign     = Mux(prodInf, signP, signC)
    val prodZero    = !nanCase && !infCase && (zeroA || zeroB)
    val bothZero    = prodZero && zeroC

    val prod     = a.sig * b.sig
    val pProd    = (47.U(6.W) - PriorityEncoder(Reverse(prod)))(5, 0)
    val expPBase = a.exp + b.exp - 46.S(EW.W)
    val eP       = expPBase + pProd.pad(EW).asSInt
    val eC       = c.exp
    val maxLead  = Mux(eP >= eC, eP, eC)
    val deltaP   = maxLead - eP
    val deltaC   = maxLead - eC

    val (termP, stickyP) = alignFmaTerm(prod, pProd, deltaP)
    val (termC, stickyC) = alignFmaTerm(c.sig, 23.U, deltaC)

    val pGreater  = termP >= termC
    val bigVal    = Mux(pGreater, termP, termC)
    val smallVal  = Mux(pGreater, termC, termP)
    val bigSt     = Mux(pGreater, stickyP, stickyC)
    val smallSt   = Mux(pGreater, stickyC, stickyP)
    val bigSign   = Mux(pGreater, signP, signC)
    val smallSign = Mux(pGreater, signC, signP)
    val sameSign  = bigSign === smallSign
    val equalVal  = termP === termC && !stickyP && !stickyC

    val sumWide   = bigVal.pad(66) + smallVal.pad(66)
    val diffWide  = bigVal.pad(66) - smallVal.pad(66)
    val carry     = sumWide(65)
    val sumMant   = Mux(carry, sumWide(65, 1), sumWide(64, 0))
    val sumSticky = bigSt || smallSt || (carry && sumWide(0))
    val diffMant  = Mux(
      smallSt,
      diffWide(64, 0) - 1.U,
      diffWide(64, 0),
    )
    val mant = Mux(sameSign, sumMant, diffMant)
    val expW = maxLead - 64.S(EW.W) +
      Mux(sameSign && carry, 1.S(EW.W), 0.S(EW.W))
    val sticky  = Mux(sameSign, sumSticky, smallSt)
    val resSign = bigSign

    val (roundedBits, roundedFlags) =
      roundPack(resSign, mant, expW, sticky, rm)

    val zeroSign = Mux(
      signP === signC,
      signP,
      rm === 2.U,
    )

    val result = WireDefault(0.U(32.W))
    val flags  = WireDefault(0.U(5.W))
    when(nanCase) {
      result := canonicalNaN
      flags  := Cat(nvCase, 0.U(4.W))
    }.elsewhen(infCase) {
      result := Cat(infSign, "h7f800000".U(31.W))
    }.elsewhen(bothZero) {
      result := Cat(zeroSign, 0.U(31.W))
    }.elsewhen(prodZero) {
      result := cBits
    }.elsewhen(zeroC) {
      val (prodBits, prodFlags) =
        roundPack(signP, prod, expPBase, false.B, rm)
      result := prodBits
      flags  := prodFlags
    }.elsewhen(!sameSign && equalVal) {
      result := Cat(zeroSign, 0.U(31.W))
    }.otherwise {
      result := roundedBits
      flags  := roundedFlags
    }
    (result, flags)
  }
}
