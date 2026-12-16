package hamshot.core

import chisel3._
import chisel3.util._

object BpuConfig {
  val BtbEntries    = 64
  val BtbIndexWidth = log2Ceil(BtbEntries)
  val BtbTagWidth   = 32 - BtbIndexWidth - 2

  val GhrWidth      = 8
  val BhtEntries    = 1 << GhrWidth
  val BhtIndexWidth = GhrWidth
}

class BpuQuery extends Bundle {
  val pc = UInt(32.W)
}

class BpuPrediction extends Bundle {
  val taken    = Bool()
  val target   = UInt(32.W)
  val bhtIndex = UInt(BpuConfig.BhtIndexWidth.W)
}

class BpuUpdate extends Bundle {
  val pc       = UInt(32.W)
  val target   = UInt(32.W)
  val taken    = Bool()
  val isBranch = Bool()
  val isCall   = Bool()
  val isReturn = Bool()
  val bhtIndex = UInt(BpuConfig.BhtIndexWidth.W)
}

class BtbEntry extends Bundle {
  val tag      = UInt(BpuConfig.BtbTagWidth.W)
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
  * - `update` is sampled on the rising clock edge and reports resolved control
  *   flow, including not-taken branches and call/return classification.
  */
class BranchPredictorIO extends Bundle {
  val query      = Input(Vec(2, new BpuQuery))
  val prediction = Output(Vec(2, new BpuPrediction))
  val update     = Input(Valid(new BpuUpdate))
}

/**
  * Gshare branch predictor with a BTB-backed target cache.
  *
  * The BTB is a direct-mapped, asynchronous-read Chisel `Mem` so the lookup
  * remains combinational. A separate resettable valid vector initializes the
  * memory entries for simulation and reset. The 2-bit direction counters are
  * indexed by PC XOR speculative global branch history (gshare).
  */
class BranchPredictor extends Module {
  val io = IO(new BranchPredictorIO)

  val btb      = Mem(BpuConfig.BtbEntries, new BtbEntry)
  val btbValid = RegInit(VecInit(Seq.fill(BpuConfig.BtbEntries)(false.B)))
  val bht      = RegInit(VecInit(Seq.fill(BpuConfig.BhtEntries)(1.U(2.W))))
  val ghr      = RegInit(0.U(BpuConfig.GhrWidth.W))

  def btbIndex(pc: UInt):    UInt = pc(BpuConfig.BtbIndexWidth + 1, 2)
  def btbTag(pc:   UInt):    UInt = pc(31, BpuConfig.BtbIndexWidth + 2)
  def gshareIndex(pc: UInt): UInt =
    pc(BpuConfig.GhrWidth + 1, 2) ^ ghr

  for (i <- 0 until 2) {
    val idx     = btbIndex(io.query(i).pc)
    val entry   = btb.read(idx)
    val hit     = btbValid(idx) && entry.tag === btbTag(io.query(i).pc)
    val bhtIdx  = gshareIndex(io.query(i).pc)
    val counter = bht(bhtIdx)

    io.prediction(i).taken  := hit && (!entry.isBranch || counter(1))
    io.prediction(i).target := Mux(
      hit,
      entry.target,
      io.query(i).pc,
    )
    io.prediction(i).bhtIndex := bhtIdx
  }

  when(io.update.valid) {
    when(io.update.bits.isBranch) {
      val idx     = io.update.bits.bhtIndex
      val oldCnt  = bht(idx)
      val nextCnt = Mux(
        io.update.bits.taken,
        Mux(oldCnt === 3.U, 3.U, oldCnt + 1.U),
        Mux(oldCnt === 0.U, 0.U, oldCnt - 1.U),
      )
      bht(idx) := nextCnt
      ghr      := Cat(ghr(BpuConfig.GhrWidth - 2, 0), io.update.bits.taken)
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
}
