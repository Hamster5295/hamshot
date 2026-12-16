package hamshot.core

import chisel3._
import chisel3.util._

class BpuQuery extends Bundle {
  val pc = UInt(32.W)
}

class BpuPrediction extends Bundle {
  val taken  = Bool()
  val target = UInt(32.W)
}

class BpuUpdate extends Bundle {
  val pc       = UInt(32.W)
  val target   = UInt(32.W)
  val taken    = Bool()
  val isCall   = Bool()
  val isReturn = Bool()
}

class BranchPredictorIO extends Bundle {
  val query      = Input(Vec(2, new BpuQuery))
  val prediction = Output(Vec(2, new BpuPrediction))
  val update     = Input(Valid(new BpuUpdate))
}

class BranchPredictor extends Module {
  val io = IO(new BranchPredictorIO)

  for (i <- 0 until 2) {
    io.prediction(i).taken  := false.B
    io.prediction(i).target := io.query(i).pc
  }
}
