package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.utils.CoreUtils.alignedNext
import hamshot.utils.CoreUtils.pcPlus2
import hamshot.utils.CoreUtils.pcPlus4

class BpuQuery extends Bundle {
  val pc = UInt(32.W)
}

class BpuPrediction(implicit p: HamshotParameters[_]) extends Bundle {
  val taken             = Bool()
  val target            = UInt(32.W)
  val targetPlus2       = UInt(32.W)
  val targetPlus4       = UInt(32.W)
  val targetAlignedNext = UInt(32.W)
  val bhtIndex          = UInt(p.Branch.Gshare.GhrWidth.W)
}

class BpuUpdate(implicit p: HamshotParameters[_]) extends Bundle {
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

class BpuRasUpdate(implicit p: HamshotParameters[_]) extends Bundle {
  val isCall   = Bool()
  val isReturn = Bool()
  val retAddr  = UInt(32.W)
}

class BpuBhtUpdate(implicit p: HamshotParameters[_]) extends Bundle {
  val isBranch = Bool()
  val taken    = Bool()
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val pc       = UInt(32.W)
}

class BpuFetchUpdate extends Bundle {
  val isBranch = Bool()
  val taken    = Bool()
}

class BpuRecover(implicit p: HamshotParameters[_]) extends Bundle {
  val pc       = UInt(32.W)
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val taken    = Bool()
  val isBranch = Bool()
  val rasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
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
  *   resolved at the issue stage; it installs target-buffer entries.
  * - `bhtUpdate` trains the bimodal/TAGE direction tables in commit order; two
  *   conditional commits in one cycle are queued so none are dropped.
  * - `fetchUpdate` shifts predicted conditional outcomes into the speculative
  *   GHR when instructions are consumed by the fetch unit.
  * - `rasUpdate` pushes/pops the speculative RAS when decoded calls/returns
  *   leave the fetch unit, and `rasCheckpoint` exports the post-instruction RAS
  *   pointer carried with each instruction for recovery on branch flushes.
  */
class BranchPredictorIO(implicit p: HamshotParameters[_]) extends Bundle {
  val query         = Input(Vec(3, new BpuQuery))
  val prediction    = Output(Vec(3, new BpuPrediction))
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
  * Two-table TAGE branch predictor with a bimodal base, target buffer and
  * speculative RAS.
  *
  * `TagePredictor`, `TargetBuffer` and `RetAddrStack` own their respective
  * tables and update state; this top level combines their combinational query
  * results into the branch prediction bundle and exports the RAS checkpoints.
  */
class BranchPredictor(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new BranchPredictorIO)

  if (p.Branch.Enabled) {
    val targetBuffer = Module(new TargetBuffer)
    val retAddrStack = Module(new RetAddrStack)
    val tage         = Module(new TagePredictor)

    targetBuffer.io.query  := io.query
    targetBuffer.io.update := io.update

    retAddrStack.io.update  := io.rasUpdate
    retAddrStack.io.recover := io.recover
    io.rasCheckpoint        := retAddrStack.io.checkpoint

    tage.io.query       := io.query
    tage.io.bhtUpdate   := io.bhtUpdate
    tage.io.fetchUpdate := io.fetchUpdate
    tage.io.recover     := io.recover

    for (i <- 0 until 3) {
      val entry    = targetBuffer.io.entry(i)
      val hit      = targetBuffer.io.hit(i)
      val returnOk = entry.isReturn && !retAddrStack.io.empty
      val target   =
        Mux(
          returnOk,
          retAddrStack.io.top,
          Mux(hit, entry.target, io.query(i).pc),
        )
      io.prediction(i).taken :=
        hit && (!entry.isCond || tage.io.prediction(i).taken)
      io.prediction(i).target            := target
      io.prediction(i).targetPlus2       := pcPlus2(target)
      io.prediction(i).targetPlus4       := pcPlus4(target)
      io.prediction(i).targetAlignedNext := alignedNext(target)
      io.prediction(i).bhtIndex          := tage.io.prediction(i).bhtIndex
    }
  } else {
    for (i <- 0 until 2) {
      io.prediction(i).taken             := false.B
      io.prediction(i).target            := io.query(i).pc
      io.prediction(i).targetPlus2       := pcPlus2(io.query(i).pc)
      io.prediction(i).targetPlus4       := pcPlus4(io.query(i).pc)
      io.prediction(i).targetAlignedNext := alignedNext(io.query(i).pc)
      io.prediction(i).bhtIndex          := 0.U
      io.rasCheckpoint(i)                := 0.U
    }
  }
}
