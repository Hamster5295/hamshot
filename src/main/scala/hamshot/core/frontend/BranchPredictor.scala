package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class BpuQuery extends Bundle {
  val pc   = UInt(32.W)
  val inst = UInt(32.W)
}

class BpuPrediction(implicit p: HamshotParameter) extends Bundle {
  val taken    = Bool()
  val target   = UInt(32.W)
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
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
}

class BtbEntry(implicit p: HamshotParameter) extends Bundle {
  val tag    = UInt(p.Branch.TargetBuf.TagWidth.W)
  val target = UInt(32.W)
}

/**
  * Predictor interface contract.
  * - `query` and `prediction` are combinational: a prediction for the current
  *   cycle's query PCs is returned in the same cycle (zero-cycle lookup).
  * - `bhtIndex` in the prediction is the gshare history-table index used for
  *   that query; it must be carried with the instruction and returned in
  *   `update` so the counter is trained at the index that was read.
  * - `update` is sampled on the rising clock edge and reports control flow
  *   resolved at the issue stage, including not-taken branches and call/return
  *   classification. Calls push `retAddr` onto the RAS and returns pop it.
  *   Training is performed in resolution order rather than commit order, so
  *   out-of-order or wrong-path resolutions may transiently train the predictor;
  *   this affects accuracy only, not architectural correctness.
  */
class BranchPredictorIO(implicit p: HamshotParameter) extends Bundle {
  val query       = Input(Vec(2, new BpuQuery))
  val prediction  = Output(Vec(2, new BpuPrediction))
  val update      = Input(Valid(new BpuUpdate))
  val bhtUpdate   = Input(Vec(2, Valid(new BpuBhtUpdate)))
  val fetchUpdate = Input(Vec(2, Valid(new BpuFetchUpdate)))
  val recover     = Input(Valid(new BpuRecover))
  val rasUpdate   = Input(Vec(2, Valid(new BpuRasUpdate)))
}

/**
  * Gshare branch predictor with a BTB-backed target cache.
  *
  * The BTB and RAS use asynchronous-read Chisel `Mem` intentionally to keep
  * the prediction lookup combinational (zero-cycle query contract); replacing
  * them with `SyncReadMem` would require adding a prediction pipeline stage.
  * A separate resettable valid vector initializes the BTB entries for
  * simulation and reset. The saturating direction counters
  * are indexed by PC XOR a global history register that is updated when
  * conditional branches resolve at the issue stage (resolution-time gshare).
  * BTB, gshare, and return-address-stack parameters come from
  * `HamshotParameter.Branch`. The RAS is also pushed/popped at resolution and
  * has no flush checkpoint/restore, which can affect prediction accuracy on
  * wrong-path or reordered call/return streams.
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
    val baseBht = RegInit(
      VecInit(Seq.fill(gshareParam.Depth)(initCnt)),
    )
    val ghr = RegInit(0.U(gshareParam.GhrWidth.W))

    val ras       = Mem(rasParam.Depth, UInt(32.W))
    val rasPtr    = RegInit(0.U(rasParam.PtrWidth.W))
    val rasEmpty  = rasPtr === 0.U
    val rasFull   = rasPtr(rasParam.PtrWidth - 1)
    val rasTopIdx = (rasPtr - 1.U)(rasParam.IndexWidth - 1, 0)
    val rasTop    = ras.read(rasTopIdx)

    def btbIndex(pc: UInt): UInt = pc(btbParam.IndexWidth, 1)
    def btbTag(pc:   UInt): UInt = pc(31, btbParam.IndexWidth + 1)

    // Two tagged TAGE tables (512 entries each) over a 2048-entry bimodal base.
    // History lengths are 10 and 18 bits; the 18-bit GHR is stored per branch
    // in the encoded bhtIndex field so commit-order training can recover the
    // exact fetch-time history.
    val tageEntries = 512
    val tageTagW    = 8
    val tageCw      = 2
    val tageHist    = Seq(10, 18)
    val tageTagMem  = Seq.fill(2)(Mem(tageEntries, UInt(tageTagW.W)))
    val tageCtrMem  = Seq.fill(2)(Mem(tageEntries, UInt(tageCw.W)))
    val tageUseMem  = Seq.fill(2)(Mem(tageEntries, UInt(2.W)))
    val tageValid   = Seq.fill(2)(
      RegInit(VecInit(Seq.fill(tageEntries)(false.B))),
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

    def tageIndex(pc: UInt, hist: UInt, len: Int): UInt = {
      val f = foldSeg(hist, len, 9)
      pc(10, 2) ^ f ^ pc(19, 11)
    }

    def tageTagOf(pc: UInt, hist: UInt, len: Int): UInt = {
      val f = foldSeg(hist, len, 8)
      pc(18, 11) ^ f ^ pc(26, 19)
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

    def branchImm(inst: UInt): UInt =
      Cat(
        Fill(20, inst(31)),
        inst(7),
        inst(30, 25),
        inst(11, 8),
        0.U(1.W),
      )
    def jalImm(inst: UInt): UInt =
      Cat(
        Fill(12, inst(31)),
        inst(19, 12),
        inst(20),
        inst(30, 21),
        0.U(1.W),
      )

    for (i <- 0 until 2) {
      val pc       = io.query(i).pc
      val inst     = io.query(i).inst
      val btbIdx   = btbIndex(pc)
      val btEntry  = btb.read(btbIdx)
      val hit      = btbValid(btbIdx) && btEntry.tag === btbTag(pc)
      val isCondBr = inst(6, 0) === "b1100011".U
      val isJal    = inst(6, 0) === "b1101111".U
      val isJalr   = inst(6, 0) === "b1100111".U
      val isReturn = isJalr &&
        (inst(19, 15) === 1.U || inst(19, 15) === 5.U)
      val returnOk     = isReturn && !rasEmpty
      val directTarget = Mux(
        isCondBr,
        pc + branchImm(inst),
        pc + jalImm(inst),
      )

      val baseIdx  = pc(baseBits + 1, 2)
      val basePred = baseBht(baseIdx)(gshareParam.RecordWidth - 1)

      val idx0    = tageIndex(pc, ghr, tageHist(0))
      val idx1    = tageIndex(pc, ghr, tageHist(1))
      val tg0     = tageTagOf(pc, ghr, tageHist(0))
      val tg1     = tageTagOf(pc, ghr, tageHist(1))
      val m0      = tageValid(0)(idx0) && tageTagMem(0).read(idx0) === tg0
      val m1      = tageValid(1)(idx1) && tageTagMem(1).read(idx1) === tg1
      val dirPred = Mux(
        m1,
        tageCtrMem(1).read(idx1)(1),
        Mux(
          m0,
          tageCtrMem(0).read(idx0)(1),
          basePred,
        ),
      )

      val btbTarget = Mux(hit, btEntry.target, pc)
      io.prediction(i).taken := Mux(
        isCondBr,
        dirPred,
        Mux(isJal, true.B, Mux(isJalr, returnOk || hit, false.B)),
      )
      io.prediction(i).target := Mux(
        isCondBr || isJal,
        directTarget,
        Mux(returnOk, rasTop, btbTarget),
      )
      io.prediction(i).bhtIndex := pc(gshareParam.GhrWidth, 1) ^ ghr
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
    when(push0) {
      ras.write(
        rasPtr(rasParam.IndexWidth - 1, 0),
        io.rasUpdate(0).bits.retAddr,
      )
    }
    val empty1 = rasPtr1 === 0.U
    val full1  = rasPtr1(rasParam.PtrWidth - 1)
    val push1  = io.rasUpdate(1).valid && io.rasUpdate(1).bits.isCall && !full1
    val pop1   = io.rasUpdate(1).valid && io.rasUpdate(1).bits.isReturn &&
      !empty1 && !push1
    val rasPtr2 = Mux(
      push1,
      (rasPtr1 + 1.U)(rasParam.PtrWidth - 1, 0),
      Mux(pop1, (rasPtr1 - 1.U)(rasParam.PtrWidth - 1, 0), rasPtr1),
    )
    when(push1) {
      ras.write(
        rasPtr1(rasParam.IndexWidth - 1, 0),
        io.rasUpdate(1).bits.retAddr,
      )
    }
    rasPtr := rasPtr2

    // BTB tags/targets are updated when a control-flow instruction resolves.
    when(io.update.valid && io.update.bits.isIndirect) {
      val writeIdx  = btbIndex(io.update.bits.pc)
      val writeData = Wire(new BtbEntry)
      writeData.tag    := btbTag(io.update.bits.pc)
      writeData.target := io.update.bits.target
      btb.write(writeIdx, writeData)
      btbValid(writeIdx) := true.B
    }

    // Commit-order TAGE training. At most one conditional branch update is
    // applied per cycle; paired conditional commits are rare.
    val upd0      = io.bhtUpdate(0)
    val upd1      = io.bhtUpdate(1)
    val use0      = upd0.valid && upd0.bits.isBranch
    val use1      = !use0 && upd1.valid && upd1.bits.isBranch
    val updValid  = use0 || use1
    val updPc     = Mux(use0, upd0.bits.pc, upd1.bits.pc)
    val updTaken  = Mux(use0, upd0.bits.taken, upd1.bits.taken)
    val updBhtIdx = Mux(use0, upd0.bits.bhtIndex, upd1.bits.bhtIndex)
    val updGhr    = updPc(gshareParam.GhrWidth, 1) ^ updBhtIdx

    val updBaseIdx = updPc(baseBits + 1, 2)
    val updBaseOld = baseBht(updBaseIdx)
    when(updValid) {
      baseBht(updBaseIdx) :=
        satCounter(updBaseOld, updTaken, maxCnt)
    }

    val uIdx0   = tageIndex(updPc, updGhr, tageHist(0))
    val uIdx1   = tageIndex(updPc, updGhr, tageHist(1))
    val uTg0    = tageTagOf(updPc, updGhr, tageHist(0))
    val uTg1    = tageTagOf(updPc, updGhr, tageHist(1))
    val uTag0   = tageTagMem(0).read(uIdx0)
    val uTag1   = tageTagMem(1).read(uIdx1)
    val uCtr0   = tageCtrMem(0).read(uIdx0)
    val uCtr1   = tageCtrMem(1).read(uIdx1)
    val uUse0   = tageUseMem(0).read(uIdx0)
    val uUse1   = tageUseMem(1).read(uIdx1)
    val uMatch0 = tageValid(0)(uIdx0) && uTag0 === uTg0
    val uMatch1 = tageValid(1)(uIdx1) && uTag1 === uTg1
    val prov1   = uMatch1
    val prov0   = uMatch0 && !uMatch1
    val provAny = uMatch0 || uMatch1
    val baseMsb = updBaseOld(gshareParam.RecordWidth - 1)
    val updPred = Mux(
      prov1,
      uCtr1(1),
      Mux(prov0, uCtr0(1), baseMsb),
    )
    val wrong = updPred =/= updTaken

    val avail0   = !tageValid(0)(uIdx0) || uUse0 === 0.U
    val avail1   = !tageValid(1)(uIdx1) || uUse1 === 0.U
    val allocCtr = Mux(updTaken, 2.U(2.W), 1.U(2.W))
    val alloc0   = wrong && !provAny && avail0
    val alloc1   = wrong && !prov1 &&
      (prov0 || (!provAny && !avail0)) && avail1

    val wr0 = prov0 || alloc0
    val wr1 = prov1 || alloc1

    when(updValid && wr0) {
      tageCtrMem(0).write(
        uIdx0,
        Mux(alloc0, allocCtr, satCounter(uCtr0, updTaken, 3.U)),
      )
      tageUseMem(0).write(
        uIdx0,
        Mux(alloc0, 0.U(2.W), satUseful(uUse0, wrong)),
      )
    }
    when(updValid && alloc0) {
      tageTagMem(0).write(uIdx0, uTg0)
      tageValid(0)(uIdx0) := true.B
    }
    when(updValid && wr1) {
      tageCtrMem(1).write(
        uIdx1,
        Mux(alloc1, allocCtr, satCounter(uCtr1, updTaken, 3.U)),
      )
      tageUseMem(1).write(
        uIdx1,
        Mux(alloc1, 0.U(2.W), satUseful(uUse1, wrong)),
      )
    }
    when(updValid && alloc1) {
      tageTagMem(1).write(uIdx1, uTg1)
      tageValid(1)(uIdx1) := true.B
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
      io.recover.bits.pc(gshareParam.GhrWidth, 1) ^
        io.recover.bits.bhtIndex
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
      io.prediction(i).taken    := false.B
      io.prediction(i).target   := io.query(i).pc
      io.prediction(i).bhtIndex := 0.U
    }
  }
}
