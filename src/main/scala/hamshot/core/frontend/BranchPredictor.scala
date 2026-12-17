package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class BpuQuery extends Bundle {
  val pc       = UInt(32.W)
  val isCondBr = Bool()
  val isJal    = Bool()
  val isJalr   = Bool()
  val isReturn = Bool()
  val imm      = UInt(32.W)
}

class BpuPrediction(implicit p: HamshotParameter) extends Bundle {
  val taken             = Bool()
  val target            = UInt(32.W)
  val targetPlus2       = UInt(32.W)
  val targetPlus4       = UInt(32.W)
  val targetAlignedNext = UInt(32.W)
  val bhtIndex          = UInt(p.Branch.Gshare.GhrWidth.W)
}

class BpuUpdate(implicit p: HamshotParameter) extends Bundle {
  val pc         = UInt(32.W)
  val target     = UInt(32.W)
  val taken      = Bool()
  val isBranch   = Bool()
  val isCall     = Bool()
  val isReturn   = Bool()
  val isIndirect = Bool()
  val retAddr    = UInt(32.W)
  val bhtIndex   = UInt(p.Branch.Gshare.GhrWidth.W)
}

class BpuRasUpdate(implicit p: HamshotParameter) extends Bundle {
  val isCall   = Bool()
  val isReturn = Bool()
  val retAddr  = UInt(32.W)
}

class BpuBhtUpdate(implicit p: HamshotParameter) extends Bundle {
  val isBranch = Bool()
  val taken    = Bool()
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val pc       = UInt(32.W)
}

class BpuFetchUpdate extends Bundle {
  val isBranch = Bool()
  val taken    = Bool()
}

class BpuRecover(implicit p: HamshotParameter) extends Bundle {
  val pc       = UInt(32.W)
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val taken    = Bool()
  val isBranch = Bool()
  val rasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

class BtbEntry(implicit p: HamshotParameter) extends Bundle {
  val tag               = UInt(p.Branch.TargetBuf.TagWidth.W)
  val target            = UInt(32.W)
  val targetPlus2       = UInt(32.W)
  val targetPlus4       = UInt(32.W)
  val targetAlignedNext = UInt(32.W)
}

class TageEntry(val tagW: Int, val ctrW: Int) extends Bundle {
  val valid = Bool()
  val tag   = UInt(tagW.W)
  val ctr   = UInt(ctrW.W)
  val use   = UInt(2.W)
}

/**
  * Predictor interface contract.
  * - `query` and `prediction` are combinational: a prediction for the current
  *   cycle's query PCs is returned in the same cycle (zero-cycle lookup).
  * - `bhtIndex` in the prediction carries the fetch-time global history XORed
  *   with a PC hash. It must be carried with the instruction and returned in
  *   `bhtUpdate` at commit so TAGE training and mispredict recovery recover the
  *   exact history that was used for prediction.
  * - `update` is sampled on the rising clock edge and reports control flow
  *   resolved at the issue stage; it installs indirect BTB target data.
  * - `bhtUpdate` trains the bimodal/TAGE direction tables in commit order; two
  *   conditional commits in one cycle are queued so none are dropped.
  * - `fetchUpdate` shifts predicted conditional outcomes into the speculative
  *   GHR when instructions are consumed by the fetch unit.
  * - `rasUpdate` pushes/pops the speculative RAS when decoded calls/returns
  *   leave the fetch unit, and `rasCheckpoint` exports the post-instruction RAS
  *   pointer carried with each instruction for recovery on branch flushes.
  */
class BranchPredictorIO(implicit p: HamshotParameter) extends Bundle {
  val query         = Input(Vec(2, new BpuQuery))
  val prediction    = Output(Vec(2, new BpuPrediction))
  val update        = Input(Valid(new BpuUpdate))
  val bhtUpdate     = Input(Vec(2, Valid(new BpuBhtUpdate)))
  val fetchUpdate   = Input(Vec(2, Valid(new BpuFetchUpdate)))
  val recover       = Input(Valid(new BpuRecover))
  val rasUpdate     = Input(Vec(2, Valid(new BpuRasUpdate)))
  val rasCheckpoint = Output(
    Vec(2, UInt(p.Branch.RetAddrStack.PtrWidth.W)),
  )
}

/**
  * Two-table TAGE branch predictor with a bimodal base, indirect BTB and
  * speculative RAS.
  *
  * All lookup tables use asynchronous-read Chisel `Mem` intentionally to keep
  * the prediction lookup combinational (zero-cycle query contract); replacing
  * them with `SyncReadMem` would require adding a prediction pipeline stage.
  * Resettable valid vectors initialize table entries for simulation and reset
  * without resetting the data arrays themselves.
  *
  * The base predictor is a bimodal counter table. Two configurable
  * tagged tables with 24/32-bit histories provide direction prediction, with
  * 3-bit saturating counters and 2-bit usefulness values. History is updated
  * speculatively at fetch and recovered on mispredict from the history snapshot
  * carried in each instruction's prediction index. Conditional, JAL and return
  * targets are decoded directly from the fetched instruction; the BTB only
  * supplies indirect target fallbacks. BTB entries are indexed on halfword PCs
  * and PC bit 1 is included in all BPU hashes so RVC instructions do not alias.
  * The RAS is updated speculatively at fetch and its pointer is restored from a
  * per-instruction checkpoint on branch flush.
  */
class BranchPredictor(implicit p: HamshotParameter) extends Module {
  val io = IO(new BranchPredictorIO)

  val btbParam    = p.Branch.TargetBuf
  val gshareParam = p.Branch.Gshare
  val rasParam    = p.Branch.RetAddrStack

  if (p.Branch.Enabled) {
    val btb      = Mem(btbParam.Depth, new BtbEntry)
    val btbValid = RegInit(VecInit(Seq.fill(btbParam.Depth)(false.B)))
    val baseBits = log2Ceil(gshareParam.Depth)
    val initCnt  = ((BigInt(1) << (gshareParam.RecordWidth - 1)) - 1)
      .U(gshareParam.RecordWidth.W)
    val maxCnt = ((BigInt(1) << gshareParam.RecordWidth) - 1).U(
      gshareParam.RecordWidth.W,
    )
    // Base counters are stored XORed with the reset value so zero-initialized
    // LUTRAM decodes to weak-not-taken from cycle 0.
    val baseBht = Mem(gshareParam.Depth, UInt(gshareParam.RecordWidth.W))
    val ghr     = RegInit(0.U(gshareParam.GhrWidth.W))

    // Even/odd banking gives each RAS bank a single write port so synthesis can
    // map the stack to distributed RAM; two consecutive pushes hit opposite banks.
    val rasHalf   = rasParam.Depth / 2
    val rasEven   = Mem(rasHalf, UInt(32.W))
    val rasOdd    = Mem(rasHalf, UInt(32.W))
    val rasPtr    = RegInit(0.U(rasParam.PtrWidth.W))
    val rasEmpty  = rasPtr === 0.U
    val rasFull   = rasPtr(rasParam.PtrWidth - 1)
    val rasTopIdx = (rasPtr - 1.U)(rasParam.IndexWidth - 1, 0)
    def rasBankIdx(idx: UInt): UInt =
      if (rasParam.IndexWidth == 1) 0.U
      else idx(rasParam.IndexWidth - 1, 1)
    val rasTop = Mux(
      rasTopIdx(0),
      rasOdd.read(rasBankIdx(rasTopIdx)),
      rasEven.read(rasBankIdx(rasTopIdx)),
    )

    def btbIndex(pc: UInt):   UInt = pc(btbParam.IndexWidth, 1)
    def btbTag(pc:   UInt):   UInt = pc(31, btbParam.IndexWidth + 1)
    def pcPlus2(x:   UInt):   UInt = (x + 2.U)(31, 0)
    def pcPlus4(x:   UInt):   UInt = (x + 4.U)(31, 0)
    def alignedNext(x: UInt): UInt =
      Cat((x(31, 3) + 1.U)(28, 0), 0.U(3.W))
    val rasTopPlus2       = pcPlus2(rasTop)
    val rasTopPlus4       = pcPlus4(rasTop)
    val rasTopAlignedNext = alignedNext(rasTop)

    // Two tagged TAGE tables over a bimodal
    // base. History lengths are 24 and 32 bits; the 32-bit GHR is folded with
    // the PC and stored per branch in bhtIndex so commit-order training can
    // recover the exact fetch-time history.
    val tageEntries = p.Branch.TageDepth
    val tageTagW    = 8
    val tageIdxW    = log2Ceil(tageEntries)
    val tageCw      = 3
    val tageHist    = Seq(24, 32)
    val tageMem     = Seq.fill(2)(
      Mem(tageEntries, new TageEntry(tageTagW, tageCw)),
    )
    def foldSeg(h: UInt, len: Int, outBits: Int): UInt = {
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

    def histHash(pc: UInt): UInt =
      foldSeg(pc(31, 1), 31, gshareParam.GhrWidth)

    def tageIndex(pc: UInt, hist: UInt, len: Int): UInt = {
      val f  = foldSeg(hist, len, tageIdxW)
      val b1 = Cat(0.U((tageIdxW - 2).W), pc(1), 0.U(1.W))
      pc(tageIdxW + 1, 2) ^ f ^ pc(2 * tageIdxW + 1, tageIdxW + 2) ^ b1
    }

    def tageTagOf(pc: UInt, hist: UInt, len: Int): UInt = {
      val f  = foldSeg(hist, len, tageTagW)
      val lo = tageIdxW + 2
      val b1 = Cat(pc(1), 0.U((tageTagW - 1).W))
      pc(lo + tageTagW - 1, lo) ^ f ^
        pc(lo + 2 * tageTagW - 1, lo + tageTagW) ^ b1
    }

    def satCounter(c: UInt, t: Bool, max: UInt): UInt =
      Mux(
        t,
        Mux(c === max, max, c + 1.U),
        Mux(c === 0.U, 0.U, c - 1.U),
      )

    def satUseful(c: UInt, wrong: Bool): UInt =
      Mux(
        wrong,
        0.U(2.W),
        Mux(c === 3.U, 3.U, c + 1.U),
      )

    for (i <- 0 until 2) {
      val pc           = io.query(i).pc
      val btbIdx       = btbIndex(pc)
      val btEntry      = btb.read(btbIdx)
      val hit          = btbValid(btbIdx) && btEntry.tag === btbTag(pc)
      val isCondBr     = io.query(i).isCondBr
      val isJal        = io.query(i).isJal
      val isJalr       = io.query(i).isJalr
      val isReturn     = io.query(i).isReturn
      val returnOk     = isReturn && !rasEmpty
      val directTarget = (pc + io.query(i).imm)(31, 0)

      val baseIdx =
        pc(baseBits + 1, 2) ^ Cat(pc(1), 0.U((baseBits - 1).W))
      val baseVal  = baseBht.read(baseIdx) ^ initCnt
      val basePred = baseVal(gshareParam.RecordWidth - 1)

      val idx0    = tageIndex(pc, ghr, tageHist(0))
      val idx1    = tageIndex(pc, ghr, tageHist(1))
      val tg0     = tageTagOf(pc, ghr, tageHist(0))
      val tg1     = tageTagOf(pc, ghr, tageHist(1))
      val qEntry0 = tageMem(0).read(idx0)
      val qEntry1 = tageMem(1).read(idx1)
      val m0      = qEntry0.valid && qEntry0.tag === tg0
      val m1      = qEntry1.valid && qEntry1.tag === tg1
      val dirPred = Mux(
        m1,
        qEntry1.ctr(tageCw - 1),
        Mux(
          m0,
          qEntry0.ctr(tageCw - 1),
          basePred,
        ),
      )

      val btbTarget      = Mux(hit, btEntry.target, pc)
      val btbPlus2       = Mux(hit, btEntry.targetPlus2, pcPlus2(pc))
      val btbPlus4       = Mux(hit, btEntry.targetPlus4, pcPlus4(pc))
      val btbAlignedNext =
        Mux(hit, btEntry.targetAlignedNext, alignedNext(pc))
      val directTake        = isCondBr || isJal
      val directPlus2       = pcPlus2(directTarget)
      val directPlus4       = pcPlus4(directTarget)
      val directAlignedNext = alignedNext(directTarget)
      val selectedTarget    = Mux(
        directTake,
        directTarget,
        Mux(returnOk, rasTop, btbTarget),
      )
      io.prediction(i).taken := Mux(
        isCondBr,
        dirPred,
        Mux(isJal, true.B, Mux(isJalr, returnOk || hit, false.B)),
      )
      io.prediction(i).target      := selectedTarget
      io.prediction(i).targetPlus2 :=
        Mux(directTake, directPlus2, Mux(returnOk, rasTopPlus2, btbPlus2))
      io.prediction(i).targetPlus4 :=
        Mux(directTake, directPlus4, Mux(returnOk, rasTopPlus4, btbPlus4))
      io.prediction(i).targetAlignedNext :=
        Mux(
          directTake,
          directAlignedNext,
          Mux(returnOk, rasTopAlignedNext, btbAlignedNext),
        )
      io.prediction(i).bhtIndex := histHash(pc) ^ ghr
    }

    // Return-address stack update from early fetch classification.
    val push0 = io.rasUpdate(0).valid && io.rasUpdate(0).bits.isCall &&
      !rasFull
    val pop0 = io.rasUpdate(0).valid && io.rasUpdate(0).bits.isReturn &&
      !rasEmpty && !push0
    val rasPtr1 = Mux(
      push0,
      (rasPtr + 1.U)(rasParam.PtrWidth - 1, 0),
      Mux(pop0, (rasPtr - 1.U)(rasParam.PtrWidth - 1, 0), rasPtr),
    )
    val rasIdx0 = rasPtr(rasParam.IndexWidth - 1, 0)
    val empty1  = rasPtr1 === 0.U
    val full1   = rasPtr1(rasParam.PtrWidth - 1)
    val push1   = io.rasUpdate(1).valid && io.rasUpdate(1).bits.isCall && !full1
    val pop1    = io.rasUpdate(1).valid && io.rasUpdate(1).bits.isReturn &&
      !empty1 && !push1
    val rasPtr2 = Mux(
      push1,
      (rasPtr1 + 1.U)(rasParam.PtrWidth - 1, 0),
      Mux(pop1, (rasPtr1 - 1.U)(rasParam.PtrWidth - 1, 0), rasPtr1),
    )
    val rasIdx1     = rasPtr1(rasParam.IndexWidth - 1, 0)
    val push0Even   = push0 && !rasIdx0(0)
    val push0Odd    = push0 && rasIdx0(0)
    val push1Even   = push1 && !rasIdx1(0)
    val push1Odd    = push1 && rasIdx1(0)
    val rasEvenIdx  = Mux(push0Even, rasBankIdx(rasIdx0), rasBankIdx(rasIdx1))
    val rasEvenData = Mux(
      push0Even,
      io.rasUpdate(0).bits.retAddr,
      io.rasUpdate(1).bits.retAddr,
    )
    val rasOddIdx  = Mux(push0Odd, rasBankIdx(rasIdx0), rasBankIdx(rasIdx1))
    val rasOddData = Mux(
      push0Odd,
      io.rasUpdate(0).bits.retAddr,
      io.rasUpdate(1).bits.retAddr,
    )
    when(push0Even || push1Even) {
      rasEven.write(rasEvenIdx, rasEvenData)
    }
    when(push0Odd || push1Odd) {
      rasOdd.write(rasOddIdx, rasOddData)
    }
    io.rasCheckpoint(0) := rasPtr1
    io.rasCheckpoint(1) := rasPtr2
    rasPtr := Mux(io.recover.valid, io.recover.bits.rasPtr, rasPtr2)

    // BTB tags/targets are updated one cycle after a control-flow instruction
    // resolves, keeping the resolve/target path off the RAM write port.
    val btbUpdValid  = RegInit(false.B)
    val btbUpdPc     = RegInit(0.U(32.W))
    val btbUpdTarget = RegInit(0.U(32.W))
    btbUpdValid := io.update.valid && io.update.bits.isIndirect
    when(io.update.valid && io.update.bits.isIndirect) {
      btbUpdPc     := io.update.bits.pc
      btbUpdTarget := io.update.bits.target
    }
    when(btbUpdValid) {
      val writeIdx  = btbIndex(btbUpdPc)
      val writeData = Wire(new BtbEntry)
      writeData.tag               := btbTag(btbUpdPc)
      writeData.target            := btbUpdTarget
      writeData.targetPlus2       := pcPlus2(btbUpdTarget)
      writeData.targetPlus4       := pcPlus4(btbUpdTarget)
      writeData.targetAlignedNext := alignedNext(btbUpdTarget)
      btb.write(writeIdx, writeData)
      btbValid(writeIdx) := true.B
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
    val updBaseOld = baseBht.read(updBaseIdx) ^ initCnt
    when(updValid) {
      baseBht.write(
        updBaseIdx,
        satCounter(updBaseOld, updTaken, maxCnt) ^ initCnt,
      )
    }

    val uIdx0   = tageIndex(updPc, updGhr, tageHist(0))
    val uIdx1   = tageIndex(updPc, updGhr, tageHist(1))
    val uTg0    = tageTagOf(updPc, updGhr, tageHist(0))
    val uTg1    = tageTagOf(updPc, updGhr, tageHist(1))
    val uEntry0 = tageMem(0).read(uIdx0)
    val uEntry1 = tageMem(1).read(uIdx1)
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
      uCtr1(tageCw - 1),
      Mux(prov0, uCtr0(tageCw - 1), baseMsb),
    )
    val wrong = updPred =/= updTaken

    val tageMaxCtr  = ((BigInt(1) << tageCw) - 1).U(tageCw.W)
    val tageInitCtr = (BigInt(1) << (tageCw - 1)).U(tageCw.W)
    val avail0      = !uValid0 || uUse0 === 0.U
    val avail1      = !uValid1 || uUse1 === 0.U
    val allocCtr    = Mux(updTaken, tageInitCtr, tageInitCtr - 1.U)
    val alloc0      = wrong && !provAny && avail0
    val alloc1      = wrong && !prov1 &&
      (prov0 || (!provAny && !avail0)) && avail1

    val wr0 = prov0 || alloc0
    val wr1 = prov1 || alloc1

    val wEntry0 = Wire(new TageEntry(tageTagW, tageCw))
    wEntry0.valid := true.B
    wEntry0.tag   := Mux(alloc0, uTg0, uTag0)
    wEntry0.ctr   := Mux(
      alloc0,
      allocCtr,
      satCounter(uCtr0, updTaken, tageMaxCtr),
    )
    wEntry0.use := Mux(alloc0, 0.U(2.W), satUseful(uUse0, wrong))
    when(updValid && wr0) {
      tageMem(0).write(uIdx0, wEntry0)
    }

    val wEntry1 = Wire(new TageEntry(tageTagW, tageCw))
    wEntry1.valid := true.B
    wEntry1.tag   := Mux(alloc1, uTg1, uTag1)
    wEntry1.ctr   := Mux(
      alloc1,
      allocCtr,
      satCounter(uCtr1, updTaken, tageMaxCtr),
    )
    wEntry1.use := Mux(alloc1, 0.U(2.W), satUseful(uUse1, wrong))
    when(updValid && wr1) {
      tageMem(1).write(uIdx1, wEntry1)
    }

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
  } else {
    for (i <- 0 until 2) {
      io.prediction(i).taken             := false.B
      io.prediction(i).target            := io.query(i).pc
      io.prediction(i).targetPlus2       := (io.query(i).pc + 2.U)(31, 0)
      io.prediction(i).targetPlus4       := (io.query(i).pc + 4.U)(31, 0)
      io.prediction(i).targetAlignedNext :=
        Cat((io.query(i).pc(31, 3) + 1.U)(28, 0), 0.U(3.W))
      io.prediction(i).bhtIndex := 0.U
      io.rasCheckpoint(i)       := 0.U
    }
  }
}
