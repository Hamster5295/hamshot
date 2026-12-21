package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.lsu.LsuUtils
import hamshot.core.rob.Completion
import hamshot.core.rob.RegWrite
import hamshot.core.rob.RobConfig

class MulResult(implicit p: HamshotParameter) extends Bundle {
  val idx    = UInt(RobConfig.IdxWidth.W)
  val pd     = UInt(p.PhysWidth.W)
  val result = UInt(32.W)
}

class ExuMulReq(implicit p: HamshotParameter) extends Bundle {
  val idx = UInt(RobConfig.IdxWidth.W)
  val pd  = UInt(p.PhysWidth.W)
  val a   = UInt(32.W)
  val b   = UInt(32.W)
  val op  = UInt(3.W)
}

class ExuMulUnitIO(implicit p: HamshotParameter) extends Bundle {
  val flush      = Input(Bool())
  val req        = Input(Valid(new ExuMulReq))
  val reqPending = Input(Bool())
  val robHead    = Input(UInt(RobConfig.IdxWidth.W))
  // Up to two mispredict redirects; each carries the redirecting ROB index.
  val kill     = Input(Vec(2, Valid(UInt(RobConfig.IdxWidth.W))))
  val compBusy = Input(Bool())

  val stall  = Output(Bool())
  val comp   = Output(Valid(new Completion))
  val wake   = Output(Valid(UInt(p.PhysWidth.W)))
  val bypass = Output(Vec(2, Valid(new RegWrite)))
}

/**
  * Two-stage fixed-latency multiply pipeline with a two-entry result queue.
  *
  * A request accepted in cycle N is captured into the S1 register at the end
  * of cycle N. During cycle N+1 the product is formed and appended to the
  * result queue, and `wake` fires for the S1 destination. The queue head is
  * presented on `comp` when it is valid and the completion port is not busy;
  * `bypass` exposes both queue entries continuously. `reqPending` reports a
  * multiply waiting at slot zero; `stall` is asserted when the queue is full
  * and the requester must wait for space. A trap clears the S1 valid bit and
  * all queue valid bits. A mispredict redirect removes queue entries younger
  * than the redirecting instruction.
  */
class ExuMulUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new ExuMulUnitIO)

  val mulPending = RegInit(
    VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new MulResult)))),
  )
  val mulS1V   = RegInit(false.B)
  val mulS1Idx = RegInit(0.U(RobConfig.IdxWidth.W))
  val mulS1Pd  = RegInit(0.U(p.PhysWidth.W))
  val mulS1A   = RegInit(0.U(32.W))
  val mulS1B   = RegInit(0.U(32.W))
  val mulS1Op  = RegInit(0.U(3.W))

  val mulHead     = mulPending(0)
  val mulComplete = mulHead.valid && !io.compBusy
  // Reserve space using only the registered queue occupancy. Letting the
  // current LSU completion combinationally free a slot would feed the L1D
  // response state into execute-stage hold and the next memory request.
  val mulSpace = !(mulPending(0).valid && mulPending(1).valid)
  val mulStall = io.reqPending && !mulSpace

  val mulCalcFull   = (mulS1A.asSInt * mulS1B.asSInt)(63, 0)
  val mulCalcLo     = mulCalcFull(31, 0).asUInt
  val mulCalcHi     = mulCalcFull(63, 32).asUInt
  val mulCorrA      = Mux(mulS1B(31), mulS1A, 0.U(32.W))
  val mulCorrB      = Mux(mulS1A(31), mulS1B, 0.U(32.W))
  val mulCorrAB     = mulCorrA + mulCorrB
  val mulCorrection = MuxLookup(mulS1Op, 0.U(32.W))(
    Seq(2.U -> mulCorrA, 3.U -> mulCorrAB),
  )
  val mulCalcHiRes = mulCalcHi + mulCorrection
  val mulCalcRes   = Mux(mulS1Op === 0.U, mulCalcLo, mulCalcHiRes)

  val captureMul = io.req.valid && !io.flush
  val captured   = Wire(Valid(new MulResult))
  captured.valid       := mulS1V
  captured.bits.idx    := mulS1Idx
  captured.bits.pd     := mulS1Pd
  captured.bits.result := mulCalcRes

  io.stall               := mulStall
  io.comp.valid          := mulComplete
  io.comp.bits           := 0.U.asTypeOf(new Completion)
  io.comp.bits.valid     := mulComplete
  io.comp.bits.idx       := mulHead.bits.idx
  io.comp.bits.pd        := mulHead.bits.pd
  io.comp.bits.result    := mulHead.bits.result
  io.wake.valid          := mulS1V && mulS1Pd.orR
  io.wake.bits           := mulS1Pd
  io.bypass(0).valid     := mulPending(0).valid
  io.bypass(0).bits.addr := mulPending(0).bits.pd
  io.bypass(0).bits.data := mulPending(0).bits.result
  io.bypass(1).valid     := mulPending(1).valid
  io.bypass(1).bits.addr := mulPending(1).bits.pd
  io.bypass(1).bits.data := mulPending(1).bits.result

  val oldAfterPop = Wire(Vec(2, Valid(new MulResult)))
  oldAfterPop(0).valid :=
    Mux(mulComplete, mulPending(1).valid, mulPending(0).valid)
  oldAfterPop(0).bits :=
    Mux(mulComplete, mulPending(1).bits, mulPending(0).bits)
  oldAfterPop(1).valid := Mux(mulComplete, false.B, mulPending(1).valid)
  oldAfterPop(1).bits  := mulPending(1).bits
  if (p.Sim) {
    assert(
      PopCount(
        VecInit(oldAfterPop.map(_.valid) :+ captured.valid).asUInt,
      ) <= 2.U,
      "MUL result queue overflow",
    )
  }
  val mulNext = Wire(Vec(2, Valid(new MulResult)))
  mulNext(0).valid := oldAfterPop(0).valid || captured.valid
  mulNext(0).bits  :=
    Mux(oldAfterPop(0).valid, oldAfterPop(0).bits, captured.bits)
  mulNext(1).valid :=
    oldAfterPop(0).valid && (oldAfterPop(1).valid || captured.valid)
  mulNext(1).bits :=
    Mux(oldAfterPop(1).valid, oldAfterPop(1).bits, captured.bits)

  when(io.flush) {
    mulS1V                        := false.B
    for (q <- mulPending) q.valid := false.B
  }.otherwise {
    mulS1V := captureMul
    when(captureMul) {
      mulS1Idx := io.req.bits.idx
      mulS1Pd  := io.req.bits.pd
      mulS1A   := io.req.bits.a
      mulS1B   := io.req.bits.b
      mulS1Op  := io.req.bits.op
    }
    for (r <- 0 until 2) {
      // Compare against both possible branch indices in parallel so the
      // ALU/mispredict result only drives the final combine.
      val idx   = mulNext(r).bits.idx
      val kill0 = io.kill(0).valid &&
        LsuUtils.youngerThanRef(idx, io.robHead, io.kill(0).bits)
      val kill1 = io.kill(1).valid &&
        LsuUtils.youngerThanRef(idx, io.robHead, io.kill(1).bits)
      mulPending(r).valid := mulNext(r).valid && !(kill0 || kill1)
      mulPending(r).bits  := mulNext(r).bits
    }
  }
}
