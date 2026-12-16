package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class BpuQuery extends Bundle {
  val pc = UInt(32.W)
}

class BpuPrediction(implicit p: HamshotParameter) extends Bundle {
  val taken    = Bool()
  val target   = UInt(32.W)
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
}

class BpuUpdate(implicit p: HamshotParameter) extends Bundle {
  val pc       = UInt(32.W)
  val target   = UInt(32.W)
  val taken    = Bool()
  val isBranch = Bool()
  val isCall   = Bool()
  val isReturn = Bool()
  val retAddr  = UInt(32.W)
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
}

class BpuRasUpdate(implicit p: HamshotParameter) extends Bundle {
  val isCall   = Bool()
  val isReturn = Bool()
  val retAddr  = UInt(32.W)
}

class BtbEntry(implicit p: HamshotParameter) extends Bundle {
  val tag      = UInt(p.Branch.TargetBuf.TagWidth.W)
  val target   = UInt(32.W)
  val isBranch = Bool()
  val isCall   = Bool()
  val isReturn = Bool()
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
  val query      = Input(Vec(2, new BpuQuery))
  val prediction = Output(Vec(2, new BpuPrediction))
  val update     = Input(Valid(new BpuUpdate))
  val rasUpdate  = Input(Vec(2, Valid(new BpuRasUpdate)))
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
    val initCnt  = ((BigInt(1) << (gshareParam.RecordWidth - 1)) - 1)
      .U(gshareParam.RecordWidth.W)
    val bht = RegInit(VecInit(Seq.fill(gshareParam.Depth)(initCnt)))
    val ghr = RegInit(0.U(gshareParam.GhrWidth.W))

    val ras       = Mem(rasParam.Depth, UInt(32.W))
    val rasPtr    = RegInit(0.U(rasParam.PtrWidth.W))
    val rasEmpty  = rasPtr === 0.U
    val rasFull   = rasPtr(rasParam.PtrWidth - 1)
    val rasTopIdx = (rasPtr - 1.U)(rasParam.IndexWidth - 1, 0)
    val rasTop    = ras.read(rasTopIdx)

    def btbIndex(pc: UInt):    UInt = pc(btbParam.IndexWidth + 1, 2)
    def btbTag(pc:   UInt):    UInt = pc(31, btbParam.IndexWidth + 2)
    def gshareIndex(pc: UInt): UInt =
      pc(gshareParam.GhrWidth + 1, 2) ^ ghr

    for (i <- 0 until 2) {
      val idx     = btbIndex(io.query(i).pc)
      val entry   = btb.read(idx)
      val hit     = btbValid(idx) && entry.tag === btbTag(io.query(i).pc)
      val bhtIdx  = gshareIndex(io.query(i).pc)
      val counter = bht(bhtIdx)

      val normalTarget = Mux(hit, entry.target, io.query(i).pc)
      val returnTarget = hit && entry.isReturn && !rasEmpty
      io.prediction(i).taken :=
        hit && (!entry.isBranch || counter(gshareParam.RecordWidth - 1))
      io.prediction(i).target := Mux(
        returnTarget,
        rasTop,
        normalTarget,
      )
      io.prediction(i).bhtIndex := bhtIdx
    }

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

    when(io.update.valid) {
      when(io.update.bits.isBranch) {
        val idx    = io.update.bits.bhtIndex
        val oldCnt = bht(idx)
        val maxCnt = ((BigInt(1) << gshareParam.RecordWidth) - 1)
          .U(gshareParam.RecordWidth.W)
        val nextCnt = Mux(
          io.update.bits.taken,
          Mux(oldCnt === maxCnt, maxCnt, oldCnt + 1.U),
          Mux(oldCnt === 0.U, 0.U, oldCnt - 1.U),
        )
        bht(idx) := nextCnt
        val nextGhr =
          Cat(ghr, io.update.bits.taken.asUInt)(gshareParam.GhrWidth - 1, 0)
        ghr := nextGhr
      }

      val writeIdx  = btbIndex(io.update.bits.pc)
      val writeData = Wire(new BtbEntry)
      writeData.tag      := btbTag(io.update.bits.pc)
      writeData.target   := io.update.bits.target
      writeData.isBranch := io.update.bits.isBranch
      writeData.isCall   := io.update.bits.isCall
      writeData.isReturn := io.update.bits.isReturn
      btb.write(writeIdx, writeData)
      btbValid(writeIdx) := true.B
    }
  } else {
    for (i <- 0 until 2) {
      io.prediction(i).taken    := false.B
      io.prediction(i).target   := io.query(i).pc
      io.prediction(i).bhtIndex := 0.U
    }
  }
}
