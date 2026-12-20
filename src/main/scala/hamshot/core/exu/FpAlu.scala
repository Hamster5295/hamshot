package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.isa.FpOp

/** Pipelined correctly rounded FP32 add/sub, FMA and conversion helpers. */
object FpAlu {
  val EW = 16

  def canonicalNaN: UInt = "h7fc00000".U(32.W)
  def signMask:     UInt = "h80000000".U(32.W)

  def isNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && bits(22, 0) =/= 0.U

  def isSNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && !bits(22) && bits(21, 0) =/= 0.U

  def isInf(bits: UInt): Bool =
    bits(30, 23) === 255.U && bits(22, 0) === 0.U

  def isZero(bits: UInt): Bool =
    bits(30, 23) === 0.U && bits(22, 0) === 0.U

  def decode(bits: UInt): FpDecoded = {
    val d      = Wire(new FpDecoded)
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

  def alignSmall(sig: UInt, diff: UInt): (UInt, Bool) = {
    val ext         = (sig << 3)(26, 0)
    val d           = diff(4, 0)
    val mask32      = (1.U(32.W) << d) - 1.U
    val shifted     = ext >> d
    val shiftSticky = (ext & mask32(26, 0)) =/= 0.U
    val truncated   = Mux(
      diff === 0.U,
      ext,
      Mux(diff >= 27.U, 0.U(27.W), shifted),
    )
    val sticky = Mux(
      diff === 0.U,
      false.B,
      Mux(diff >= 27.U, sig =/= 0.U, shiftSticky),
    )
    (truncated, sticky)
  }

  def alignFmaTerm(sig: UInt, p: UInt, delta: SInt): (UInt, Bool) = {
    val keep        = 64
    val shift       = keep.S(EW.W) - delta - p.pad(EW).asSInt
    val leftAmt     = shift.asUInt(7, 0)
    val rightAmt    = (-shift).asUInt
    val rightShift  = rightAmt(6, 0)
    val mask        = (1.U(1.W) << rightShift) - 1.U
    val leftOut     = (sig.pad(keep + 1) << leftAmt)(keep, 0)
    val rightOut    = sig.pad(keep + 1) >> rightShift
    val rightSticky = (sig.pad(keep + 1) & mask) =/= 0.U
    val out         = Mux(
      shift >= 0.S,
      leftOut,
      Mux(rightAmt >= (keep + 1).U, 0.U((keep + 1).W), rightOut),
    )
    val st = Mux(
      shift >= 0.S,
      false.B,
      Mux(rightAmt >= (keep + 1).U, sig =/= 0.U, rightSticky),
    )
    (out, st)
  }

  def roundStage1(in: FpRoundInput): FpRoundS1 = {
    val out    = Wire(new FpRoundS1)
    val W      = 65
    val manOut = 23
    val minExp = (-126).S(EW.W)

    val p         = (W - 1).U(EW.W) - PriorityEncoder(Reverse(in.mant)).pad(EW)
    val eNorm     = in.exp + p.asSInt
    val subBranch = eNorm < minExp
    val eOut      = Mux(subBranch, minExp, eNorm)
    val shift     = eOut - manOut.S(EW.W) - in.exp
    val tooFar    = shift > W.S(EW.W)

    out.sign          := in.sign
    out.mant          := in.mant
    out.rm            := in.rm
    out.extSticky     := in.extSticky
    out.shift         := shift
    out.eOut          := eOut
    out.subBranch     := subBranch
    out.tooFar        := tooFar
    out.special       := in.special
    out.specialResult := in.specialResult
    out.specialFlags  := in.specialFlags
    out
  }

  def roundStage2(s1: FpRoundS1): FpRoundS2 = {
    val out    = Wire(new FpRoundS2)
    val W      = 65
    val manOut = 23

    val shift     = s1.shift
    val leftAmt   = Mux(shift < 0.S, -shift, 0.S(EW.W))
    val leftClamp = Mux(leftAmt > manOut.S(EW.W), manOut.S(EW.W), leftAmt)
    val lAmt      = leftClamp.asUInt(4, 0)
    val qL        = (s1.mant << lAmt)(24, 0)

    val rightS = Mux(
      s1.tooFar,
      (W + 1).S(EW.W),
      Mux(shift > 0.S, shift, 0.S(EW.W)),
    )
    val sAmt      = rightS.asUInt(6, 0)
    val qR        = (s1.mant >> sAmt)(24, 0)
    val lower     = s1.mant & ((1.U(1.W) << sAmt) - 1.U)
    val guardBit  = (lower >> (sAmt - 1.U))(0)
    val belowMask = (1.U(1.W) << (sAmt - 1.U)) - 1.U
    val stickyBit = (lower & belowMask) =/= 0.U

    val qRaw  = Mux(shift <= 0.S, qL, qR)
    val guard = Mux(
      shift <= 0.S,
      false.B,
      Mux(s1.tooFar, false.B, guardBit),
    )
    val stickyRound = Mux(
      shift <= 0.S,
      false.B,
      Mux(s1.tooFar, s1.mant =/= 0.U, stickyBit),
    )
    val stickyEff = stickyRound || s1.extSticky
    val inexact   = guard || stickyEff

    out.sign          := s1.sign
    out.rm            := s1.rm
    out.eOut          := s1.eOut
    out.subBranch     := s1.subBranch
    out.qRaw          := qRaw
    out.guard         := guard
    out.stickyEff     := stickyEff
    out.inexact       := inexact
    out.special       := s1.special
    out.specialResult := s1.specialResult
    out.specialFlags  := s1.specialFlags
    out
  }

  def roundStage3(s2: FpRoundS2): (UInt, UInt) = {
    val manOut = 23
    val maxExp = 127.S(EW.W)

    val qRaw    = s2.qRaw
    val guard   = s2.guard
    val inexact = s2.inexact
    val lsb     = qRaw(0)
    val roundUp = MuxLookup(s2.rm, false.B)(
      Seq(
        0.U -> (guard && (s2.stickyEff || lsb)),
        1.U -> false.B,
        2.U -> ((guard || s2.stickyEff) && s2.sign),
        3.U -> ((guard || s2.stickyEff) && !s2.sign),
        4.U -> guard,
      ),
    )
    val qRounded = qRaw + roundUp
    val qPad     = qRounded.pad(manOut + 2)
    val carryN   = qPad(manOut + 1)
    val qNormal  = Mux(carryN, qPad >> 1, qPad)
    val eNormal  = s2.eOut + Mux(carryN, 1.S(EW.W), 0.S(EW.W))
    val ovf      = !s2.subBranch && (eNormal > maxExp)

    val normalBits = Cat(
      s2.sign,
      (eNormal + 127.S(EW.W)).asUInt(7, 0),
      qNormal(manOut - 1, 0),
    )
    val subBits = Mux(
      qPad(manOut),
      Cat(s2.sign, 1.U(8.W), 0.U(23.W)),
      Cat(s2.sign, 0.U(8.W), qPad(manOut - 1, 0)),
    )

    val infMag = "h7f800000".U(31.W)
    val maxMag = "h7f7fffff".U(31.W)
    val ovfMag = MuxLookup(s2.rm, infMag)(
      Seq(
        1.U -> maxMag,
        2.U -> Mux(s2.sign, infMag, maxMag),
        3.U -> Mux(s2.sign, maxMag, infMag),
      ),
    )
    val ovfBits = Cat(s2.sign, ovfMag)
    val bits    = Mux(
      qRounded === 0.U,
      Cat(s2.sign, 0.U(31.W)),
      Mux(ovf, ovfBits, Mux(s2.subBranch, subBits, normalBits)),
    )
    val uf    = s2.subBranch && inexact && (!qPad(manOut) || !guard)
    val nx    = inexact || ovf
    val flags = Cat(false.B, false.B, ovf, uf, nx)

    (
      Mux(s2.special, s2.specialResult, bits),
      Mux(s2.special, s2.specialFlags, flags),
    )
  }

  // -------------------------------------------------------------------------
  // Add/sub stages
  // -------------------------------------------------------------------------

  def addStage1(src1: UInt, src2: UInt, isSub: Bool, rm: UInt): FpAddA1 = {
    val out        = Wire(new FpAddA1)
    val a          = decode(src1)
    val b          = decode(src2)
    val signB      = b.sign ^ isSub
    val nanA       = isNaN(src1)
    val nanB       = isNaN(src2)
    val snanA      = isSNaN(src1)
    val snanB      = isSNaN(src2)
    val infA       = isInf(src1)
    val infB       = isInf(src2)
    val zeroA      = isZero(src1)
    val zeroB      = isZero(src2)
    val magGreater = (a.exp > b.exp) ||
      (a.exp === b.exp && a.sig >= b.sig)
    val equalMag = a.exp === b.exp && a.sig === b.sig
    val bigSig   = Mux(magGreater, a.sig, b.sig)
    val bigExp   = Mux(magGreater, a.exp, b.exp)
    val bigSign  = Mux(magGreater, a.sign, signB)
    val smallSig = Mux(magGreater, b.sig, a.sig)
    val smallExp = Mux(magGreater, b.exp, a.exp)
    val expDiff  = (bigExp - smallExp).asUInt

    out.src1     := src1
    out.src2     := src2
    out.rm       := rm
    out.signB    := signB
    out.nanA     := nanA
    out.nanB     := nanB
    out.snanA    := snanA
    out.snanB    := snanB
    out.infA     := infA
    out.infB     := infB
    out.zeroA    := zeroA
    out.zeroB    := zeroB
    out.equalMag := equalMag
    out.bigSig   := bigSig
    out.bigExp   := bigExp
    out.bigSign  := bigSign
    out.smallSig := smallSig
    out.expDiff  := expDiff
    out
  }

  def addStage2(a1: FpAddA1): FpAddA2 = {
    val out                       = Wire(new FpAddA2)
    val (smallTrunc, smallSticky) = alignSmall(a1.smallSig, a1.expDiff)
    val bigExt                    = (a1.bigSig << 3)(26, 0)
    out.src1        := a1.src1
    out.src2        := a1.src2
    out.rm          := a1.rm
    out.signB       := a1.signB
    out.nanA        := a1.nanA
    out.nanB        := a1.nanB
    out.snanA       := a1.snanA
    out.snanB       := a1.snanB
    out.infA        := a1.infA
    out.infB        := a1.infB
    out.zeroA       := a1.zeroA
    out.zeroB       := a1.zeroB
    out.equalMag    := a1.equalMag
    out.bigExp      := a1.bigExp
    out.bigSign     := a1.bigSign
    out.bigExt      := bigExt
    out.smallTrunc  := smallTrunc
    out.smallSticky := smallSticky
    out
  }

  def addStage3(a2: FpAddA2): FpRoundInput = {
    val out       = Wire(new FpRoundInput)
    val signA     = a2.src1(31)
    val sameSign  = signA === a2.signB
    val sumWide   = a2.bigExt.pad(28) + a2.smallTrunc.pad(28)
    val diffWide  = a2.bigExt.pad(28) - a2.smallTrunc.pad(28)
    val carry     = sumWide(27)
    val sumMant   = Mux(carry, sumWide(27, 1), sumWide(26, 0))
    val sumSticky = a2.smallSticky || (carry && sumWide(0))
    val diffMant  = Mux(
      a2.smallSticky,
      diffWide(26, 0) - 1.U,
      diffWide(26, 0),
    )
    val mant = Mux(sameSign, sumMant, diffMant)
    val expW = a2.bigExp - 26.S(EW.W) +
      Mux(sameSign && carry, 1.S(EW.W), 0.S(EW.W))
    val sticky = Mux(sameSign, sumSticky, a2.smallSticky)

    val exactZeroOpposite = !sameSign && a2.equalMag
    val zeroSign          = Mux(sameSign, signA, a2.rm === 2.U)
    val bMag              = Cat(a2.signB, a2.src2(30, 0))

    val specialResult = WireDefault(0.U(32.W))
    val specialFlags  = WireDefault(0.U(5.W))
    val special       = WireDefault(false.B)

    when(a2.nanA || a2.nanB) {
      special       := true.B
      specialResult := canonicalNaN
      specialFlags  := Cat(a2.snanA || a2.snanB, 0.U(4.W))
    }.elsewhen(a2.infA && a2.infB && signA =/= a2.signB) {
      special       := true.B
      specialResult := canonicalNaN
      specialFlags  := "h10".U(5.W)
    }.elsewhen(a2.infA) {
      special       := true.B
      specialResult := Cat(signA, "h7f800000".U(31.W))
    }.elsewhen(a2.infB) {
      special       := true.B
      specialResult := Cat(a2.signB, "h7f800000".U(31.W))
    }.elsewhen(a2.zeroA && a2.zeroB) {
      special       := true.B
      specialResult := Cat(zeroSign, 0.U(31.W))
    }.elsewhen(a2.zeroA) {
      special       := true.B
      specialResult := bMag
    }.elsewhen(a2.zeroB) {
      special       := true.B
      specialResult := a2.src1
    }.elsewhen(exactZeroOpposite) {
      special       := true.B
      specialResult := Cat(zeroSign, 0.U(31.W))
    }

    out.sign          := a2.bigSign
    out.mant          := mant.pad(65)
    out.exp           := expW
    out.extSticky     := sticky
    out.rm            := a2.rm
    out.special       := special
    out.specialResult := specialResult
    out.specialFlags  := specialFlags
    out
  }

  // -------------------------------------------------------------------------
  // FMA stages
  // -------------------------------------------------------------------------

  def fmaStage1(
      aBits: UInt,
      bBits: UInt,
      cBits: UInt,
      rm:    UInt,
  ): FpFmaF1 = {
    val out   = Wire(new FpFmaF1)
    val a     = decode(aBits)
    val b     = decode(bBits)
    val c     = decode(cBits)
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

    val signP       = a.sign ^ b.sign
    val signC       = c.sign
    val prodInvalid = (infA && zeroB) || (zeroA && infB)
    val prodInf     = !nanA && !nanB && (infA || infB) && !zeroA && !zeroB
    val infMinus    = prodInf && infC && signP =/= signC
    val nanCase     = nanA || nanB || nanC || prodInvalid || infMinus
    val nvCase      = snanA || snanB || snanC || prodInvalid || infMinus
    val infCase     = !nanCase && (prodInf || infC)
    val infSign     = Mux(prodInf, signP, signC)
    val prodZero    = !nanCase && !infCase && (zeroA || zeroB)
    val bothZero    = prodZero && zeroC

    out.a        := a
    out.b        := b
    out.c        := c
    out.cBits    := cBits
    out.rm       := rm
    out.signP    := signP
    out.signC    := signC
    out.nanCase  := nanCase
    out.nvCase   := nvCase
    out.infCase  := infCase
    out.infSign  := infSign
    out.prodZero := prodZero
    out.bothZero := bothZero
    out.zeroC    := zeroC
    out
  }

  def fmaStage2(f1: FpFmaF1): FpFmaF2 = {
    val out = Wire(new FpFmaF2)
    out.a        := f1.a
    out.b        := f1.b
    out.c        := f1.c
    out.cBits    := f1.cBits
    out.rm       := f1.rm
    out.signP    := f1.signP
    out.signC    := f1.signC
    out.nanCase  := f1.nanCase
    out.nvCase   := f1.nvCase
    out.infCase  := f1.infCase
    out.infSign  := f1.infSign
    out.prodZero := f1.prodZero
    out.bothZero := f1.bothZero
    out.zeroC    := f1.zeroC
    out.prod     := f1.a.sig * f1.b.sig
    out
  }

  def fmaStage3(f2: FpFmaF2): FpFmaF3 = {
    val out      = Wire(new FpFmaF3)
    val prod     = f2.prod
    val pProd    = (47.U(6.W) - PriorityEncoder(Reverse(prod)))(5, 0)
    val expPBase = f2.a.exp + f2.b.exp - 46.S(EW.W)
    val eP       = expPBase + pProd.pad(EW).asSInt
    val eC       = f2.c.exp
    val maxLead  = Mux(eP >= eC, eP, eC)
    val deltaP   = maxLead - eP
    val deltaC   = maxLead - eC

    out.prod     := prod
    out.pProd    := pProd
    out.expPBase := expPBase
    out.maxLead  := maxLead
    out.deltaP   := deltaP
    out.deltaC   := deltaC
    out.c        := f2.c
    out.cBits    := f2.cBits
    out.rm       := f2.rm
    out.signP    := f2.signP
    out.signC    := f2.signC
    out.nanCase  := f2.nanCase
    out.nvCase   := f2.nvCase
    out.infCase  := f2.infCase
    out.infSign  := f2.infSign
    out.prodZero := f2.prodZero
    out.bothZero := f2.bothZero
    out.zeroC    := f2.zeroC
    out
  }

  def fmaStage4(f3: FpFmaF3): FpFmaF4 = {
    val out              = Wire(new FpFmaF4)
    val (termP, stickyP) = alignFmaTerm(f3.prod, f3.pProd, f3.deltaP)
    val (termC, stickyC) = alignFmaTerm(f3.c.sig, 23.U, f3.deltaC)
    out.termP    := termP
    out.termC    := termC
    out.stickyP  := stickyP
    out.stickyC  := stickyC
    out.prod     := f3.prod
    out.expPBase := f3.expPBase
    out.maxLead  := f3.maxLead
    out.cBits    := f3.cBits
    out.rm       := f3.rm
    out.signP    := f3.signP
    out.signC    := f3.signC
    out.nanCase  := f3.nanCase
    out.nvCase   := f3.nvCase
    out.infCase  := f3.infCase
    out.infSign  := f3.infSign
    out.prodZero := f3.prodZero
    out.bothZero := f3.bothZero
    out.zeroC    := f3.zeroC
    out
  }

  def fmaStage5(f4: FpFmaF4): FpFmaF5 = {
    val out       = Wire(new FpFmaF5)
    val pGreater  = f4.termP >= f4.termC
    val equalVal  = f4.termP === f4.termC && !f4.stickyP && !f4.stickyC
    val bigVal    = Mux(pGreater, f4.termP, f4.termC)
    val smallVal  = Mux(pGreater, f4.termC, f4.termP)
    val bigSt     = Mux(pGreater, f4.stickyP, f4.stickyC)
    val smallSt   = Mux(pGreater, f4.stickyC, f4.stickyP)
    val bigSign   = Mux(pGreater, f4.signP, f4.signC)
    val smallSign = Mux(pGreater, f4.signC, f4.signP)
    val sameSign  = bigSign === smallSign
    val zeroSign  = Mux(f4.signP === f4.signC, f4.signP, f4.rm === 2.U)

    val specialResult = WireDefault(0.U(32.W))
    val specialFlags  = WireDefault(0.U(5.W))
    val special       = WireDefault(false.B)
    when(f4.nanCase) {
      special       := true.B
      specialResult := canonicalNaN
      specialFlags  := Cat(f4.nvCase, 0.U(4.W))
    }.elsewhen(f4.infCase) {
      special       := true.B
      specialResult := Cat(f4.infSign, "h7f800000".U(31.W))
    }.elsewhen(f4.bothZero) {
      special       := true.B
      specialResult := Cat(zeroSign, 0.U(31.W))
    }.elsewhen(f4.prodZero) {
      special       := true.B
      specialResult := f4.cBits
    }.elsewhen(!sameSign && equalVal) {
      special       := true.B
      specialResult := Cat(zeroSign, 0.U(31.W))
    }

    out.bigVal        := bigVal
    out.smallVal      := smallVal
    out.bigSt         := bigSt
    out.smallSt       := smallSt
    out.bigSign       := bigSign
    out.sameSign      := sameSign
    out.prod          := f4.prod
    out.expPBase      := f4.expPBase
    out.maxLead       := f4.maxLead
    out.rm            := f4.rm
    out.signP         := f4.signP
    out.zeroC         := f4.zeroC
    out.special       := special
    out.specialResult := specialResult
    out.specialFlags  := specialFlags
    out
  }

  def fmaStage6(f5: FpFmaF5): FpRoundInput = {
    val out       = Wire(new FpRoundInput)
    val sumWide   = f5.bigVal.pad(66) + f5.smallVal.pad(66)
    val diffWide  = f5.bigVal.pad(66) - f5.smallVal.pad(66)
    val carry     = sumWide(65)
    val sumMant   = Mux(carry, sumWide(65, 1), sumWide(64, 0))
    val sumSticky = f5.bigSt || f5.smallSt || (carry && sumWide(0))
    val diffMant  = Mux(
      f5.smallSt,
      diffWide(64, 0) - 1.U,
      diffWide(64, 0),
    )
    val mant = Mux(f5.sameSign, sumMant, diffMant)
    val expW = f5.maxLead - 64.S(EW.W) +
      Mux(f5.sameSign && carry, 1.S(EW.W), 0.S(EW.W))
    val sticky = Mux(f5.sameSign, sumSticky, f5.smallSt)

    out.sign          := Mux(f5.zeroC, f5.signP, f5.bigSign)
    out.mant          := Mux(f5.zeroC, f5.prod.pad(65), mant)
    out.exp           := Mux(f5.zeroC, f5.expPBase, expW)
    out.extSticky     := Mux(f5.zeroC, false.B, sticky)
    out.rm            := f5.rm
    out.special       := f5.special
    out.specialResult := f5.specialResult
    out.specialFlags  := f5.specialFlags
    out
  }

  // -------------------------------------------------------------------------
  // Conversion stages
  // -------------------------------------------------------------------------

  def miscStage1(
      op:   FpOp.Type,
      src1: UInt,
      rm:   UInt,
  ): FpMiscM1 = {
    val out      = Wire(new FpMiscM1)
    val sign     = src1(31)
    val expField = src1(30, 23)
    val frac     = src1(22, 0)
    val isNaN    = expField === 255.U && frac =/= 0.U
    val isInf    = expField === 255.U && frac === 0.U
    val mant = Mux(expField === 0.U, Cat(0.U(1.W), frac), Cat(1.U(1.W), frac))
    val e    = Mux(
      expField === 0.U,
      (-126).S(10.W),
      expField.pad(10).asSInt - 127.S(10.W),
    )

    val unsigned   = op === FpOp.fcvtWU || op === FpOp.fcvtSWU
    val wideSigned = Cat(sign, src1).asSInt
    val intMag     = Mux(
      op === FpOp.fcvtSWU,
      Cat(0.U(1.W), src1),
      Mux(sign, (-wideSigned).asUInt, Cat(0.U(1.W), src1)),
    )

    out.op          := op
    out.rm          := rm
    out.fpSign      := sign
    out.fpMant      := mant
    out.fpExp       := e
    out.fpIsNaN     := isNaN
    out.fpIsInf     := isInf
    out.fpUnsigned  := unsigned
    out.intSign     := !unsigned && sign
    out.intMag      := intMag
    out.intIsZero   := intMag === 0.U
    out.intUnsigned := unsigned
    out
  }

  def miscStage2(m1: FpMiscM1): FpMiscM2 = {
    val out          = Wire(new FpMiscM2)
    val e            = m1.fpExp
    val mant         = m1.fpMant
    val rightSh      = Mux(e < 23.S(10.W), (23.S(10.W) - e).asUInt, 0.U)
    val rightGt24    = rightSh > 24.U
    val rightClamped = Mux(rightGt24, 24.U, rightSh)(4, 0)
    val leftAmt      = Mux(
      e >= 23.S(10.W) && e < 32.S(10.W),
      (e - 23.S(10.W)).asUInt(3, 0),
      0.U(4.W),
    )

    val p   = (32.U(6.W) - PriorityEncoder(Reverse(m1.intMag)))(5, 0)
    val shR = Mux(p > 23.U, p - 23.U, 0.U)
    val shL = Mux(p < 23.U, 23.U - p, 0.U)

    out.op           := m1.op
    out.rm           := m1.rm
    out.fpSign       := m1.fpSign
    out.fpMant       := mant
    out.fpExp        := e
    out.fpIsNaN      := m1.fpIsNaN
    out.fpIsInf      := m1.fpIsInf
    out.fpUnsigned   := m1.fpUnsigned
    out.rightGt24    := rightGt24
    out.rightClamped := rightClamped
    out.leftAmt      := leftAmt
    out.intSign      := m1.intSign
    out.intMag       := m1.intMag
    out.intIsZero    := m1.intIsZero
    out.intUnsigned  := m1.intUnsigned
    out.intP         := p
    out.intShR       := shR
    out.intShL       := shL
    out
  }

  def miscStage3(m2: FpMiscM2): FpMiscM3 = {
    val out            = Wire(new FpMiscM3)
    val mant           = m2.fpMant
    val rightShClamped = m2.rightClamped
    val intPartSmall   = (mant >> rightShClamped)(23, 0)
    val guardSmall     = Mux(
      rightShClamped === 0.U || m2.rightGt24,
      false.B,
      (mant >> (rightShClamped - 1.U))(0),
    )
    val stickySmall = Mux(
      rightShClamped === 0.U,
      false.B,
      Mux(
        m2.rightGt24,
        mant =/= 0.U,
        (mant & ((1.U(32.W) << (rightShClamped - 1.U)) - 1.U)(23, 0)) =/= 0.U,
      ),
    )
    val leftShifted = (mant.pad(64) << m2.leftAmt)(63, 0)
    val magWide     = Mux(
      m2.fpExp >= 23.S(10.W),
      Mux(m2.fpExp >= 32.S(10.W), 0.U(64.W), leftShifted),
      intPartSmall.pad(64),
    )
    val anyLost = guardSmall || stickySmall

    val mantSmall = (m2.intMag << m2.intShL)(23, 0)
    val mantLarge = (m2.intMag >> m2.intShR)(23, 0)
    val mantRaw   = Mux(m2.intP > 23.U, mantLarge, mantSmall)
    val guard     = Mux(
      m2.intP > 23.U,
      Mux(m2.intShR === 0.U, false.B, (m2.intMag >> (m2.intShR - 1.U))(0)),
      false.B,
    )
    val intStickyMask = (1.U(33.W) << (m2.intShR - 1.U)) - 1.U
    val sticky        = Mux(
      m2.intP > 23.U,
      Mux(
        m2.intShR <= 1.U,
        false.B,
        (m2.intMag & intStickyMask) =/= 0.U,
      ),
      false.B,
    )
    val intAnyLost = guard || sticky

    out.op          := m2.op
    out.rm          := m2.rm
    out.fpSign      := m2.fpSign
    out.fpIsNaN     := m2.fpIsNaN
    out.fpIsInf     := m2.fpIsInf
    out.fpUnsigned  := m2.fpUnsigned
    out.fpMagWide   := magWide
    out.guardSmall  := guardSmall
    out.stickySmall := stickySmall
    out.anyLost     := anyLost
    out.fpExp       := m2.fpExp
    out.intSign     := m2.intSign
    out.intIsZero   := m2.intIsZero
    out.intMantRaw  := mantRaw
    out.intGuard    := guard
    out.intSticky   := sticky
    out.intAnyLost  := intAnyLost
    out.intP        := m2.intP
    out
  }

  def miscStage4(m3: FpMiscM3): FpMiscOut = {
    val out     = Wire(new FpMiscOut)
    val fpToInt = m3.op === FpOp.fcvtW || m3.op === FpOp.fcvtWU

    val lsb      = m3.fpMagWide(0)
    val roundInc = MuxLookup(m3.rm, false.B)(
      Seq(
        0.U -> (m3.guardSmall && (m3.stickySmall || lsb)),
        1.U -> false.B,
        2.U -> (m3.anyLost && m3.fpSign),
        3.U -> (m3.anyLost && !m3.fpSign),
        4.U -> m3.guardSmall,
      ),
    )
    val roundedMag  = m3.fpMagWide + roundInc
    val expTooLarge = m3.fpExp >= 32.S(10.W)
    val outOfRange  = expTooLarge || Mux(
      m3.fpUnsigned,
      (m3.fpSign && roundedMag =/= 0.U) || roundedMag > "hffffffff".U(64.W),
      Mux(
        m3.fpSign,
        roundedMag > "h80000000".U(64.W),
        roundedMag > "h7fffffff".U(64.W),
      ),
    )
    val invalid     = m3.fpIsNaN || m3.fpIsInf || outOfRange
    val maxVal      = Mux(m3.fpUnsigned, "hffffffff".U, "h7fffffff".U)
    val minVal      = Mux(m3.fpUnsigned, "h00000000".U, "h80000000".U)
    val overflowVal = Mux(m3.fpSign, minVal, maxVal)
    val mag32       = roundedMag(31, 0)
    val signedVal   = Mux(m3.fpSign, 0.U(32.W) - mag32, mag32)
    val normalVal   = Mux(m3.fpUnsigned, Mux(m3.fpSign, 0.U, mag32), signedVal)
    val fpResult    = Mux(
      m3.fpIsNaN,
      maxVal,
      Mux(m3.fpIsInf, overflowVal, Mux(outOfRange, overflowVal, normalVal)),
    )
    val fpNx    = !invalid && (m3.fpExp < 23.S(10.W)) && m3.anyLost
    val fpFlags = Cat(invalid, false.B, false.B, false.B, fpNx)

    val intLsb      = m3.intMantRaw(0)
    val intRoundInc = MuxLookup(m3.rm, false.B)(
      Seq(
        0.U -> (m3.intGuard && (m3.intSticky || intLsb)),
        1.U -> false.B,
        2.U -> (m3.intAnyLost && m3.intSign),
        3.U -> (m3.intAnyLost && !m3.intSign),
        4.U -> m3.intGuard,
      ),
    )
    val intMantWide = Cat(0.U(1.W), m3.intMantRaw) + intRoundInc
    val intCarry    = intMantWide(24)
    val intMantNorm =
      Mux(intCarry, (intMantWide >> 1)(23, 0), intMantWide(23, 0))
    val intExpFinal = Mux(intCarry, m3.intP + 1.U, m3.intP)
    val intExpWide  = intExpFinal.pad(8) + 127.U(8.W)
    val intExpField = intExpWide(7, 0)
    val intResult   = Mux(
      m3.intIsZero,
      Cat(m3.intSign, 0.U(31.W)),
      Cat(m3.intSign, intExpField, intMantNorm(22, 0)),
    )
    val intFlags = Cat(false.B, false.B, false.B, false.B, m3.intAnyLost)

    out.result := Mux(fpToInt, fpResult, intResult)
    out.flags  := Mux(fpToInt, fpFlags, intFlags)
    out
  }
}

class FpDecoded extends Bundle {
  val sign = Bool()
  val sig  = UInt(24.W)
  val exp  = SInt(FpAlu.EW.W)
}

class FpRoundInput extends Bundle {
  val sign          = Bool()
  val mant          = UInt(65.W)
  val exp           = SInt(FpAlu.EW.W)
  val extSticky     = Bool()
  val rm            = UInt(3.W)
  val special       = Bool()
  val specialResult = UInt(32.W)
  val specialFlags  = UInt(5.W)
}

class FpRoundS1 extends Bundle {
  val sign          = Bool()
  val mant          = UInt(65.W)
  val rm            = UInt(3.W)
  val extSticky     = Bool()
  val shift         = SInt(FpAlu.EW.W)
  val eOut          = SInt(FpAlu.EW.W)
  val subBranch     = Bool()
  val tooFar        = Bool()
  val special       = Bool()
  val specialResult = UInt(32.W)
  val specialFlags  = UInt(5.W)
}

class FpRoundS2 extends Bundle {
  val sign          = Bool()
  val rm            = UInt(3.W)
  val eOut          = SInt(FpAlu.EW.W)
  val subBranch     = Bool()
  val qRaw          = UInt(25.W)
  val guard         = Bool()
  val stickyEff     = Bool()
  val inexact       = Bool()
  val special       = Bool()
  val specialResult = UInt(32.W)
  val specialFlags  = UInt(5.W)
}

class FpAddA1 extends Bundle {
  val src1     = UInt(32.W)
  val src2     = UInt(32.W)
  val rm       = UInt(3.W)
  val signB    = Bool()
  val nanA     = Bool()
  val nanB     = Bool()
  val snanA    = Bool()
  val snanB    = Bool()
  val infA     = Bool()
  val infB     = Bool()
  val zeroA    = Bool()
  val zeroB    = Bool()
  val equalMag = Bool()
  val bigSig   = UInt(24.W)
  val bigExp   = SInt(FpAlu.EW.W)
  val bigSign  = Bool()
  val smallSig = UInt(24.W)
  val expDiff  = UInt(FpAlu.EW.W)
}

class FpAddA2 extends Bundle {
  val src1        = UInt(32.W)
  val src2        = UInt(32.W)
  val rm          = UInt(3.W)
  val signB       = Bool()
  val nanA        = Bool()
  val nanB        = Bool()
  val snanA       = Bool()
  val snanB       = Bool()
  val infA        = Bool()
  val infB        = Bool()
  val zeroA       = Bool()
  val zeroB       = Bool()
  val equalMag    = Bool()
  val bigExp      = SInt(FpAlu.EW.W)
  val bigSign     = Bool()
  val bigExt      = UInt(27.W)
  val smallTrunc  = UInt(27.W)
  val smallSticky = Bool()
}

class FpFmaF1 extends Bundle {
  val a        = new FpDecoded
  val b        = new FpDecoded
  val c        = new FpDecoded
  val cBits    = UInt(32.W)
  val rm       = UInt(3.W)
  val signP    = Bool()
  val signC    = Bool()
  val nanCase  = Bool()
  val nvCase   = Bool()
  val infCase  = Bool()
  val infSign  = Bool()
  val prodZero = Bool()
  val bothZero = Bool()
  val zeroC    = Bool()
}

class FpFmaF2 extends Bundle {
  val a        = new FpDecoded
  val b        = new FpDecoded
  val c        = new FpDecoded
  val cBits    = UInt(32.W)
  val rm       = UInt(3.W)
  val signP    = Bool()
  val signC    = Bool()
  val nanCase  = Bool()
  val nvCase   = Bool()
  val infCase  = Bool()
  val infSign  = Bool()
  val prodZero = Bool()
  val bothZero = Bool()
  val zeroC    = Bool()
  val prod     = UInt(48.W)
}

class FpFmaF3 extends Bundle {
  val prod     = UInt(48.W)
  val pProd    = UInt(6.W)
  val expPBase = SInt(FpAlu.EW.W)
  val maxLead  = SInt(FpAlu.EW.W)
  val deltaP   = SInt(FpAlu.EW.W)
  val deltaC   = SInt(FpAlu.EW.W)
  val c        = new FpDecoded
  val cBits    = UInt(32.W)
  val rm       = UInt(3.W)
  val signP    = Bool()
  val signC    = Bool()
  val nanCase  = Bool()
  val nvCase   = Bool()
  val infCase  = Bool()
  val infSign  = Bool()
  val prodZero = Bool()
  val bothZero = Bool()
  val zeroC    = Bool()
}

class FpFmaF4 extends Bundle {
  val termP    = UInt(65.W)
  val termC    = UInt(65.W)
  val stickyP  = Bool()
  val stickyC  = Bool()
  val prod     = UInt(48.W)
  val expPBase = SInt(FpAlu.EW.W)
  val maxLead  = SInt(FpAlu.EW.W)
  val cBits    = UInt(32.W)
  val rm       = UInt(3.W)
  val signP    = Bool()
  val signC    = Bool()
  val nanCase  = Bool()
  val nvCase   = Bool()
  val infCase  = Bool()
  val infSign  = Bool()
  val prodZero = Bool()
  val bothZero = Bool()
  val zeroC    = Bool()
}

class FpFmaF5 extends Bundle {
  val bigVal        = UInt(65.W)
  val smallVal      = UInt(65.W)
  val bigSt         = Bool()
  val smallSt       = Bool()
  val bigSign       = Bool()
  val sameSign      = Bool()
  val prod          = UInt(48.W)
  val expPBase      = SInt(FpAlu.EW.W)
  val maxLead       = SInt(FpAlu.EW.W)
  val rm            = UInt(3.W)
  val signP         = Bool()
  val zeroC         = Bool()
  val special       = Bool()
  val specialResult = UInt(32.W)
  val specialFlags  = UInt(5.W)
}

class FpMiscM1 extends Bundle {
  val op          = FpOp()
  val rm          = UInt(3.W)
  val fpSign      = Bool()
  val fpMant      = UInt(24.W)
  val fpExp       = SInt(10.W)
  val fpIsNaN     = Bool()
  val fpIsInf     = Bool()
  val fpUnsigned  = Bool()
  val intSign     = Bool()
  val intMag      = UInt(33.W)
  val intIsZero   = Bool()
  val intUnsigned = Bool()
}

class FpMiscM2 extends Bundle {
  val op           = FpOp()
  val rm           = UInt(3.W)
  val fpSign       = Bool()
  val fpMant       = UInt(24.W)
  val fpExp        = SInt(10.W)
  val fpIsNaN      = Bool()
  val fpIsInf      = Bool()
  val fpUnsigned   = Bool()
  val rightGt24    = Bool()
  val rightClamped = UInt(5.W)
  val leftAmt      = UInt(4.W)
  val intSign      = Bool()
  val intMag       = UInt(33.W)
  val intIsZero    = Bool()
  val intUnsigned  = Bool()
  val intP         = UInt(6.W)
  val intShR       = UInt(6.W)
  val intShL       = UInt(6.W)
}

class FpMiscM3 extends Bundle {
  val op          = FpOp()
  val rm          = UInt(3.W)
  val fpSign      = Bool()
  val fpIsNaN     = Bool()
  val fpIsInf     = Bool()
  val fpUnsigned  = Bool()
  val fpMagWide   = UInt(64.W)
  val guardSmall  = Bool()
  val stickySmall = Bool()
  val anyLost     = Bool()
  val fpExp       = SInt(10.W)
  val intSign     = Bool()
  val intIsZero   = Bool()
  val intMantRaw  = UInt(24.W)
  val intGuard    = Bool()
  val intSticky   = Bool()
  val intAnyLost  = Bool()
  val intP        = UInt(6.W)
}

class FpMiscOut extends Bundle {
  val result = UInt(32.W)
  val flags  = UInt(5.W)
}

class FpRoundPipeIO extends Bundle {
  val in     = Input(new FpRoundInput)
  val result = Output(UInt(32.W))
  val flags  = Output(UInt(5.W))
}

class FpRoundPipe extends Module {
  val io              = IO(new FpRoundPipeIO)
  val r1              = RegNext(FpAlu.roundStage1(io.in))
  val r2              = RegNext(FpAlu.roundStage2(r1))
  val (result, flags) = FpAlu.roundStage3(r2)
  io.result := result
  io.flags  := flags
}
object FpRoundPipe {
  val Latency = 2
}

class FpAddSubPipeIO extends Bundle {
  val src1   = Input(UInt(32.W))
  val src2   = Input(UInt(32.W))
  val isSub  = Input(Bool())
  val rm     = Input(UInt(3.W))
  val result = Output(UInt(32.W))
  val flags  = Output(UInt(5.W))
}

class FpAddSubPipe extends Module {
  val io    = IO(new FpAddSubPipeIO)
  val a1    = RegNext(FpAlu.addStage1(io.src1, io.src2, io.isSub, io.rm))
  val a2    = RegNext(FpAlu.addStage2(a1))
  val a3    = RegNext(FpAlu.addStage3(a2))
  val round = Module(new FpRoundPipe)
  round.io.in := a3
  io.result   := round.io.result
  io.flags    := round.io.flags
}
object FpAddSubPipe {
  val Latency = 3 + FpRoundPipe.Latency
}

class FpFmaPipeIO extends Bundle {
  val a      = Input(UInt(32.W))
  val b      = Input(UInt(32.W))
  val c      = Input(UInt(32.W))
  val rm     = Input(UInt(3.W))
  val result = Output(UInt(32.W))
  val flags  = Output(UInt(5.W))
}

class FpFmaPipe extends Module {
  val io    = IO(new FpFmaPipeIO)
  val f1    = RegNext(FpAlu.fmaStage1(io.a, io.b, io.c, io.rm))
  val f2    = RegNext(FpAlu.fmaStage2(f1))
  val f3    = RegNext(FpAlu.fmaStage3(f2))
  val f4    = RegNext(FpAlu.fmaStage4(f3))
  val f5    = RegNext(FpAlu.fmaStage5(f4))
  val f6    = RegNext(FpAlu.fmaStage6(f5))
  val round = Module(new FpRoundPipe)
  round.io.in := f6
  io.result   := round.io.result
  io.flags    := round.io.flags
}
object FpFmaPipe {
  val Latency = 6 + FpRoundPipe.Latency
}

class FpMiscPipeIO extends Bundle {
  val op     = Input(FpOp())
  val src1   = Input(UInt(32.W))
  val rm     = Input(UInt(3.W))
  val result = Output(UInt(32.W))
  val flags  = Output(UInt(5.W))
}

class FpMiscPipe extends Module {
  val io = IO(new FpMiscPipeIO)
  val m1 = RegNext(FpAlu.miscStage1(io.op, io.src1, io.rm))
  val m2 = RegNext(FpAlu.miscStage2(m1))
  val m3 = RegNext(FpAlu.miscStage3(m2))
  val m4 = RegNext(FpAlu.miscStage4(m3))
  io.result := m4.result
  io.flags  := m4.flags
}
object FpMiscPipe {
  val Latency = 4
}
