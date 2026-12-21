package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.lsu.LsuUtils
import hamshot.core.rob.Completion
import hamshot.core.rob.RegWrite
import hamshot.core.rob.RobConfig

class MulResult(implicit p: HamshotParameters[_]) extends Bundle {
  val idx    = UInt(RobConfig.IdxWidth.W)
  val pd     = UInt(p.PhysWidth.W)
  val result = UInt(32.W)
}

class ExuMulReq(implicit p: HamshotParameters[_]) extends Bundle {
  val idx = UInt(RobConfig.IdxWidth.W)
  val pd  = UInt(p.PhysWidth.W)
  val a   = UInt(32.W)
  val b   = UInt(32.W)
  val op  = UInt(3.W)
}

class ExuMulUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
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
class ExuMulUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new ExuMulUnitIO)

  val pending = RegInit(
    VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new MulResult)))),
  )
  val s1Valid = RegInit(false.B)
  val s1Idx   = RegInit(0.U(RobConfig.IdxWidth.W))
  val s1Pd    = RegInit(0.U(p.PhysWidth.W))
  val s1A     = RegInit(0.U(32.W))
  val s1B     = RegInit(0.U(32.W))
  val s1Op    = RegInit(0.U(3.W))

  val head     = pending(0)
  val complete = head.valid && !io.compBusy
  // Reserve space using only the registered queue occupancy. Letting the
  // current LSU completion combinationally free a slot would feed the L1D
  // response state into execute-stage hold and the next memory request.
  val space = !(pending(0).valid && pending(1).valid)
  val stall = io.reqPending && !space

  val calcFull   = (s1A.asSInt * s1B.asSInt)(63, 0)
  val calcLo     = calcFull(31, 0).asUInt
  val calcHi     = calcFull(63, 32).asUInt
  val corrA      = Mux(s1B(31), s1A, 0.U(32.W))
  val corrB      = Mux(s1A(31), s1B, 0.U(32.W))
  val corrAB     = corrA + corrB
  val correction = MuxLookup(s1Op, 0.U(32.W))(
    Seq(2.U -> corrA, 3.U -> corrAB),
  )
  val calcHiRes = calcHi + correction
  val calcRes   = Mux(s1Op === 0.U, calcLo, calcHiRes)

  val capture  = io.req.valid && !io.flush
  val captured = Wire(Valid(new MulResult))
  captured.valid       := s1Valid
  captured.bits.idx    := s1Idx
  captured.bits.pd     := s1Pd
  captured.bits.result := calcRes

  io.stall               := stall
  io.comp.valid          := complete
  io.comp.bits           := 0.U.asTypeOf(new Completion)
  io.comp.bits.valid     := complete
  io.comp.bits.idx       := head.bits.idx
  io.comp.bits.pd        := head.bits.pd
  io.comp.bits.result    := head.bits.result
  io.wake.valid          := s1Valid && s1Pd.orR
  io.wake.bits           := s1Pd
  io.bypass(0).valid     := pending(0).valid
  io.bypass(0).bits.addr := pending(0).bits.pd
  io.bypass(0).bits.data := pending(0).bits.result
  io.bypass(1).valid     := pending(1).valid
  io.bypass(1).bits.addr := pending(1).bits.pd
  io.bypass(1).bits.data := pending(1).bits.result

  val oldAfterPop = Wire(Vec(2, Valid(new MulResult)))
  oldAfterPop(0).valid :=
    Mux(complete, pending(1).valid, pending(0).valid)
  oldAfterPop(0).bits :=
    Mux(complete, pending(1).bits, pending(0).bits)
  oldAfterPop(1).valid := Mux(complete, false.B, pending(1).valid)
  oldAfterPop(1).bits  := pending(1).bits
  if (p.Sim) {
    assert(
      PopCount(
        VecInit(oldAfterPop.map(_.valid) :+ captured.valid).asUInt,
      ) <= 2.U,
      "MUL result queue overflow",
    )
  }
  val next = Wire(Vec(2, Valid(new MulResult)))
  next(0).valid := oldAfterPop(0).valid || captured.valid
  next(0).bits  :=
    Mux(oldAfterPop(0).valid, oldAfterPop(0).bits, captured.bits)
  next(1).valid :=
    oldAfterPop(0).valid && (oldAfterPop(1).valid || captured.valid)
  next(1).bits :=
    Mux(oldAfterPop(1).valid, oldAfterPop(1).bits, captured.bits)

  when(io.flush) {
    s1Valid                    := false.B
    for (q <- pending) q.valid := false.B
  }.otherwise {
    s1Valid := capture
    when(capture) {
      s1Idx := io.req.bits.idx
      s1Pd  := io.req.bits.pd
      s1A   := io.req.bits.a
      s1B   := io.req.bits.b
      s1Op  := io.req.bits.op
    }
    for (r <- 0 until 2) {
      // Compare against both possible branch indices in parallel so the
      // ALU/mispredict result only drives the final combine.
      val idx   = next(r).bits.idx
      val kill0 = io.kill(0).valid &&
        LsuUtils.youngerThanRef(idx, io.robHead, io.kill(0).bits)
      val kill1 = io.kill(1).valid &&
        LsuUtils.youngerThanRef(idx, io.robHead, io.kill(1).bits)
      pending(r).valid := next(r).valid && !(kill0 || kill1)
      pending(r).bits  := next(r).bits
    }
  }
}
