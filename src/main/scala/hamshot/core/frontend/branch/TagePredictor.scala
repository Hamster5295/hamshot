package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class TageEntry(val tagW: Int, val ctrW: Int) extends Bundle {
  val valid = Bool()
  val tag   = UInt(tagW.W)
  val ctr   = UInt(ctrW.W)
  val use   = UInt(2.W)
}

class TagePrediction(implicit p: HamshotParameters[_]) extends Bundle {
  val taken    = Bool()
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
}

class TagePredictorIO(implicit p: HamshotParameters[_]) extends Bundle {
  val query       = Input(Vec(3, new BpuQuery))
  val prediction  = Output(Vec(3, new TagePrediction))
  val bhtUpdate   = Input(Vec(2, Valid(new BpuBhtUpdate)))
  val fetchUpdate = Input(Vec(2, Valid(new BpuFetchUpdate)))
  val recover     = Input(Valid(new BpuRecover))
}

/**
  * Bimodal base predictor plus two tagged TAGE tables.
  *
  * Query and speculative history use asynchronous-read `Mem` entries to keep
  * the prediction lookup combinational. Commit-order training uses a two-entry
  * pending queue so two conditional branches can retire in one cycle without
  * adding a second table write port.
  */
class TagePredictor(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new TagePredictorIO)

  private val gshareParam = p.Branch.Gshare
  private val baseBits    = log2Ceil(gshareParam.Depth)
  private val initCnt     = ((BigInt(1) << (gshareParam.RecordWidth - 1)) - 1)
    .U(gshareParam.RecordWidth.W)
  private val maxCnt = ((BigInt(1) << gshareParam.RecordWidth) - 1).U(
    gshareParam.RecordWidth.W,
  )

  // Base counters are stored XORed with the reset value so zero-initialized
  // LUTRAM decodes to weak-not-taken from cycle 0. ASIC builds bank the
  // async-read arrays and pipeline the write port to cut fanout; FPGA/sim
  // builds keep the single inferred memory.
  private val ghr           = RegInit(0.U(gshareParam.GhrWidth.W))
  private val baseDepth     = gshareParam.Depth
  private val baseBankDepth =
    if (p.UseSram) math.min(64, baseDepth) else baseDepth
  private val baseBankCount = baseDepth / baseBankDepth
  private val baseLowBits   = log2Ceil(baseBankDepth)
  private val baseBankBits  =
    if (baseBankCount > 1) log2Ceil(baseBankCount) else 0
  private val baseBhtLegacy =
    if (!p.UseSram) Some(Mem(baseDepth, UInt(gshareParam.RecordWidth.W)))
    else None
  private val baseBanks =
    Seq.fill(if (p.UseSram) baseBankCount else 0)(
      Mem(baseBankDepth, UInt(gshareParam.RecordWidth.W)),
    )
  private val baseWrValid =
    if (p.UseSram) Some(RegInit(false.B)) else None
  private val baseWrBank =
    if (p.UseSram) Some(RegInit(0.U(math.max(1, baseBankBits).W))) else None
  private val baseWrLow =
    if (p.UseSram) Some(RegInit(0.U(baseLowBits.W))) else None
  private val baseWrData =
    if (p.UseSram) {
      Some(Seq.fill(baseBankCount)(RegInit(0.U(gshareParam.RecordWidth.W))))
    } else {
      None
    }

  private val entries        = p.Branch.TageDepth
  private val tagW           = 8
  private val idxW           = log2Ceil(entries)
  private val ctrW           = 3
  private val histLens       = Seq(24, 32)
  private val tableBankDepth =
    if (p.UseSram) math.min(64, entries) else entries
  private val tableBankCount = entries / tableBankDepth
  private val tableLowBits   = log2Ceil(tableBankDepth)
  private val tableBankBits  =
    if (tableBankCount > 1) log2Ceil(tableBankCount) else 0
  private val tablesLegacy =
    Seq.fill(if (!p.UseSram) 2 else 0)(
      Mem(entries, new TageEntry(tagW, ctrW)),
    )
  private val tables =
    Seq.fill(if (p.UseSram) 2 else 0)(
      Seq.fill(tableBankCount)(Mem(tableBankDepth, new TageEntry(tagW, ctrW))),
    )
  private val tableWrValid =
    Seq.fill(if (p.UseSram) 2 else 0)(RegInit(false.B))
  private val tableWrBank =
    Seq.fill(if (p.UseSram) 2 else 0)(
      RegInit(0.U(math.max(1, tableBankBits).W)),
    )
  private val tableWrLow =
    Seq.fill(if (p.UseSram) 2 else 0)(RegInit(0.U(tableLowBits.W)))
  private val tableWrData =
    Seq.fill(if (p.UseSram) 2 else 0)(
      Seq.fill(tableBankCount)(
        RegInit(0.U.asTypeOf(new TageEntry(tagW, ctrW))),
      ),
    )

  private def splitBaseIdx(idx: UInt): (UInt, UInt) =
    if (baseBankCount == 1) (0.U(1.W), idx)
    else (idx(baseBits - 1, baseLowBits), idx(baseLowBits - 1, 0))

  private def readBase(idx: UInt): UInt =
    if (!p.UseSram) {
      baseBhtLegacy.get.read(idx)
    } else {
      val (bank, low) = splitBaseIdx(idx)
      val raw         =
        if (baseBankCount == 1) baseBanks(0).read(low)
        else VecInit(baseBanks.map(_.read(low)))(bank)
      val pendingData =
        if (baseBankCount == 1) baseWrData.get(0)
        else VecInit(baseWrData.get)(bank)
      val pending = baseWrValid.get && baseWrLow.get === low &&
        (if (baseBankCount == 1) true.B else baseWrBank.get === bank)
      Mux(pending, pendingData, raw)
    }

  private def writeBase(wrEn: Bool, idx: UInt, data: UInt): Unit =
    if (!p.UseSram) {
      when(wrEn) {
        baseBhtLegacy.get.write(idx, data)
      }
    } else {
      val (bank, low) = splitBaseIdx(idx)
      baseWrValid.get := wrEn
      when(wrEn) {
        baseWrBank.get := bank
        baseWrLow.get  := low
      }
      for (b <- 0 until baseBankCount) {
        val selUpd =
          if (baseBankCount == 1) true.B else bank === b.U
        val selWr =
          if (baseBankCount == 1) true.B else baseWrBank.get === b.U
        when(wrEn && selUpd) {
          baseWrData.get(b) := data
        }
        when(baseWrValid.get && selWr) {
          baseBanks(b).write(baseWrLow.get, baseWrData.get(b))
        }
      }
    }

  private def splitTableIdx(idx: UInt): (UInt, UInt) =
    if (tableBankCount == 1) (0.U(1.W), idx)
    else (idx(idxW - 1, tableLowBits), idx(tableLowBits - 1, 0))

  private def readTable(t: Int, idx: UInt): TageEntry =
    if (!p.UseSram) {
      tablesLegacy(t).read(idx)
    } else {
      val (bank, low) = splitTableIdx(idx)
      val raw         =
        if (tableBankCount == 1) tables(t)(0).read(low)
        else VecInit(tables(t).map(_.read(low)))(bank)
      val pendingData =
        if (tableBankCount == 1) tableWrData(t)(0)
        else VecInit(tableWrData(t))(bank)
      val pending = tableWrValid(t) && tableWrLow(t) === low &&
        (if (tableBankCount == 1) true.B else tableWrBank(t) === bank)
      val res = Wire(new TageEntry(tagW, ctrW))
      when(pending) {
        res := pendingData
      }.otherwise {
        res := raw
      }
      res
    }

  private def writeTable(
      t:    Int,
      wrEn: Bool,
      idx:  UInt,
      data: TageEntry,
  ): Unit =
    if (!p.UseSram) {
      when(wrEn) {
        tablesLegacy(t).write(idx, data)
      }
    } else {
      val (bank, low) = splitTableIdx(idx)
      tableWrValid(t) := wrEn
      when(wrEn) {
        tableWrBank(t) := bank
        tableWrLow(t)  := low
      }
      for (b <- 0 until tableBankCount) {
        val selUpd =
          if (tableBankCount == 1) true.B else bank === b.U
        val selWr =
          if (tableBankCount == 1) true.B else tableWrBank(t) === b.U
        when(wrEn && selUpd) {
          tableWrData(t)(b) := data
        }
        when(tableWrValid(t) && selWr) {
          tables(t)(b).write(tableWrLow(t), tableWrData(t)(b))
        }
      }
    }

  private def foldSeg(h: UInt, len: Int, outBits: Int): UInt = {
    val chunks = (len + outBits - 1) / outBits
    val parts  = (0 until chunks).map { c =>
      val lo    = c * outBits
      val hi    = math.min(len, lo + outBits) - 1
      val w     = hi - lo + 1
      val piece = h(hi, lo)
      if (w == outBits) piece
      else Cat(0.U((outBits - w).W), piece)
    }
    parts.reduce(_ ^ _)
  }

  private def histHash(pc: UInt): UInt =
    foldSeg(pc(31, 1), 31, gshareParam.GhrWidth)

  private def indexOf(pc: UInt, hist: UInt, len: Int): UInt = {
    val f  = foldSeg(hist, len, idxW)
    val b1 = Cat(0.U((idxW - 2).W), pc(1), 0.U(1.W))
    pc(idxW + 1, 2) ^ f ^ pc(2 * idxW + 1, idxW + 2) ^ b1
  }

  private def tagOf(pc: UInt, hist: UInt, len: Int): UInt = {
    val f  = foldSeg(hist, len, tagW)
    val lo = idxW + 2
    val b1 = Cat(pc(1), 0.U((tagW - 1).W))
    pc(lo + tagW - 1, lo) ^ f ^
      pc(lo + 2 * tagW - 1, lo + tagW) ^ b1
  }

  private def satCounter(c: UInt, t: Bool, max: UInt): UInt =
    Mux(
      t,
      Mux(c === max, max, c + 1.U),
      Mux(c === 0.U, 0.U, c - 1.U),
    )

  private def satUseful(c: UInt, wrong: Bool): UInt =
    Mux(
      wrong,
      0.U(2.W),
      Mux(c === 3.U, 3.U, c + 1.U),
    )

  for (i <- 0 until 3) {
    val pc      = io.query(i).pc
    val baseIdx =
      pc(baseBits + 1, 2) ^ Cat(pc(1), 0.U((baseBits - 1).W))
    val baseVal  = readBase(baseIdx) ^ initCnt
    val basePred = baseVal(gshareParam.RecordWidth - 1)

    val idx0    = indexOf(pc, ghr, histLens(0))
    val idx1    = indexOf(pc, ghr, histLens(1))
    val tg0     = tagOf(pc, ghr, histLens(0))
    val tg1     = tagOf(pc, ghr, histLens(1))
    val qEntry0 = readTable(0, idx0)
    val qEntry1 = readTable(1, idx1)
    val m0      = qEntry0.valid && qEntry0.tag === tg0
    val m1      = qEntry1.valid && qEntry1.tag === tg1
    val dirPred = Mux(
      m1,
      qEntry1.ctr(ctrW - 1),
      Mux(
        m0,
        qEntry0.ctr(ctrW - 1),
        basePred,
      ),
    )
    io.prediction(i).taken    := dirPred
    io.prediction(i).bhtIndex := histHash(pc) ^ ghr
  }

  // Commit-order TAGE training. Two conditional branches can retire in the
  // same cycle; a two-entry pending queue preserves both updates while
  // keeping a single training write port on the base and tagged tables.
  val in0V   = io.bhtUpdate(0).valid && io.bhtUpdate(0).bits.isBranch
  val in1V   = io.bhtUpdate(1).valid && io.bhtUpdate(1).bits.isBranch
  val c0V    = in0V || in1V
  val c0Bits = Mux(in0V, io.bhtUpdate(0).bits, io.bhtUpdate(1).bits)
  val c1V    = in0V && in1V
  val c1Bits = io.bhtUpdate(1).bits

  val qCount = RegInit(0.U(2.W))
  val q0     = RegInit(0.U.asTypeOf(new BpuBhtUpdate))
  val q1     = RegInit(0.U.asTypeOf(new BpuBhtUpdate))
  val hasQ   = qCount =/= 0.U
  // Train one cycle after arbitration. This breaks the path from commit
  // (including redirect suppression) through table read/modify/write.
  val updValid  = RegNext(hasQ || c0V, false.B)
  val updBits   = RegEnable(Mux(hasQ, q0, c0Bits), hasQ || c0V)
  val updPc     = updBits.pc
  val updTaken  = updBits.taken
  val updBhtIdx = updBits.bhtIndex
  val updGhr    = histHash(updPc) ^ updBhtIdx

  val nq0    = WireDefault(0.U.asTypeOf(new BpuBhtUpdate))
  val nq1    = WireDefault(0.U.asTypeOf(new BpuBhtUpdate))
  val nCount = WireDefault(0.U(2.W))
  switch(qCount) {
    is(0.U) {
      when(c1V) {
        nq0    := c1Bits
        nCount := 1.U
      }
    }
    is(1.U) {
      when(c0V) {
        nq0 := c0Bits
        when(c1V) {
          nq1    := c1Bits
          nCount := 2.U
        }.otherwise {
          nCount := 1.U
        }
      }
    }
    is(2.U) {
      nq0 := q1
      when(c0V) {
        nq1    := c0Bits
        nCount := 2.U
      }.otherwise {
        nCount := 1.U
      }
    }
  }
  qCount := nCount
  q0     := nq0
  q1     := nq1

  val updBaseIdx = updPc(baseBits + 1, 2) ^
    Cat(updPc(1), 0.U((baseBits - 1).W))
  val updBaseOld = readBase(updBaseIdx) ^ initCnt
  val newBaseVal = satCounter(updBaseOld, updTaken, maxCnt) ^ initCnt
  writeBase(updValid, updBaseIdx, newBaseVal)

  val uIdx0   = indexOf(updPc, updGhr, histLens(0))
  val uIdx1   = indexOf(updPc, updGhr, histLens(1))
  val uTg0    = tagOf(updPc, updGhr, histLens(0))
  val uTg1    = tagOf(updPc, updGhr, histLens(1))
  val uEntry0 = readTable(0, uIdx0)
  val uEntry1 = readTable(1, uIdx1)
  val uTag0   = uEntry0.tag
  val uTag1   = uEntry1.tag
  val uCtr0   = uEntry0.ctr
  val uCtr1   = uEntry1.ctr
  val uUse0   = uEntry0.use
  val uUse1   = uEntry1.use
  val uValid0 = uEntry0.valid
  val uValid1 = uEntry1.valid
  val uMatch0 = uValid0 && uTag0 === uTg0
  val uMatch1 = uValid1 && uTag1 === uTg1
  val prov1   = uMatch1
  val prov0   = uMatch0 && !uMatch1
  val provAny = uMatch0 || uMatch1
  val baseMsb = updBaseOld(gshareParam.RecordWidth - 1)
  val updPred = Mux(
    prov1,
    uCtr1(ctrW - 1),
    Mux(prov0, uCtr0(ctrW - 1), baseMsb),
  )
  val wrong = updPred =/= updTaken

  val maxCtr   = ((BigInt(1) << ctrW) - 1).U(ctrW.W)
  val initCtr  = (BigInt(1) << (ctrW - 1)).U(ctrW.W)
  val avail0   = !uValid0 || uUse0 === 0.U
  val avail1   = !uValid1 || uUse1 === 0.U
  val allocCtr = Mux(updTaken, initCtr, initCtr - 1.U)
  val alloc0   = wrong && !provAny && avail0
  val alloc1   = wrong && !prov1 &&
    (prov0 || (!provAny && !avail0)) && avail1

  val wr0 = prov0 || alloc0
  val wr1 = prov1 || alloc1

  val wEntry0 = Wire(new TageEntry(tagW, ctrW))
  wEntry0.valid := true.B
  wEntry0.tag   := Mux(alloc0, uTg0, uTag0)
  wEntry0.ctr   := Mux(
    alloc0,
    allocCtr,
    satCounter(uCtr0, updTaken, maxCtr),
  )
  wEntry0.use := Mux(alloc0, 0.U(2.W), satUseful(uUse0, wrong))
  writeTable(0, updValid && wr0, uIdx0, wEntry0)

  val wEntry1 = Wire(new TageEntry(tagW, ctrW))
  wEntry1.valid := true.B
  wEntry1.tag   := Mux(alloc1, uTg1, uTag1)
  wEntry1.ctr   := Mux(
    alloc1,
    allocCtr,
    satCounter(uCtr1, updTaken, maxCtr),
  )
  wEntry1.use := Mux(alloc1, 0.U(2.W), satUseful(uUse1, wrong))
  writeTable(1, updValid && wr1, uIdx1, wEntry1)

  val fetch0Valid =
    io.fetchUpdate(0).valid && io.fetchUpdate(0).bits.isBranch
  val fetch1Valid =
    io.fetchUpdate(1).valid && io.fetchUpdate(1).bits.isBranch
  val ghrAfter0 = Mux(
    fetch0Valid,
    Cat(ghr, io.fetchUpdate(0).bits.taken.asUInt)(
      gshareParam.GhrWidth - 1,
      0,
    ),
    ghr,
  )
  val ghrAfter1 = Mux(
    fetch1Valid,
    Cat(ghrAfter0, io.fetchUpdate(1).bits.taken.asUInt)(
      gshareParam.GhrWidth - 1,
      0,
    ),
    ghrAfter0,
  )
  val ghrBeforeRecover =
    histHash(io.recover.bits.pc) ^ io.recover.bits.bhtIndex
  val ghrRecovered = Mux(
    io.recover.bits.isBranch,
    Cat(ghrBeforeRecover, io.recover.bits.taken.asUInt)(
      gshareParam.GhrWidth - 1,
      0,
    ),
    ghrBeforeRecover,
  )
  ghr := Mux(io.recover.valid, ghrRecovered, ghrAfter1)
}
