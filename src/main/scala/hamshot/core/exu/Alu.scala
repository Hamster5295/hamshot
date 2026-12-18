package hamshot.core.exu

import chisel3._
import chisel3.dontTouch
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.AluOp

class AluIO(implicit p: HamshotParameter) extends Bundle {
  val op     = Input(AluOp())
  val a      = Input(UInt(p.XLEN.W))
  val b      = Input(UInt(p.XLEN.W))
  val result = Output(UInt(p.XLEN.W))
  val equal  = Output(Bool())
  val lt     = Output(Bool())
  val ltu    = Output(Bool())
}

/** Combinational ALU: result and comparison flags are valid in the same cycle. */
class Alu(implicit p: HamshotParameter) extends Module {
  val io = IO(new AluIO)

  // Keep the carry-propagating add/sub path separate from the early logical,
  // shift and compare results so the late adder output only crosses one mux.
  val isSub    = io.op === AluOp.sub
  val isAddSub = isSub || io.op === AluOp.add
  val bEff     = Mux(isSub, ~io.b, io.b)
  val sum      = (io.a + bEff + isSub.asUInt)(p.XLEN - 1, 0)

  // Two 4:1 LUT6 stages plus one 2:1 stage implement each variable shift.
  val sh = io.b(4, 0)
  def mux4(sel: UInt, a0: Bool, a1: Bool, a2: Bool, a3: Bool): Bool =
    Mux(sel(1), Mux(sel(0), a3, a2), Mux(sel(0), a1, a0))
  def leftShift(x: UInt): UInt = {
    val s0 = Wire(Vec(32, Bool()))
    for (i <- 0 until 32) {
      s0(i) := mux4(
        sh(1, 0),
        x(i),
        if (i >= 1) x(i - 1) else false.B,
        if (i >= 2) x(i - 2) else false.B,
        if (i >= 3) x(i - 3) else false.B,
      )
    }
    val s1 = Wire(Vec(32, Bool()))
    for (i <- 0 until 32) {
      s1(i) := mux4(
        sh(3, 2),
        s0(i),
        if (i >= 4) s0(i - 4) else false.B,
        if (i >= 8) s0(i - 8) else false.B,
        if (i >= 12) s0(i - 12) else false.B,
      )
    }
    dontTouch(s0)
    dontTouch(s1)
    VecInit((0 until 32).map { i =>
      Mux(sh(4), if (i >= 16) s1(i - 16) else false.B, s1(i))
    }).asUInt
  }
  def rightShift(x: UInt, fill: Bool): UInt = {
    val s0 = Wire(Vec(32, Bool()))
    for (i <- 0 until 32) {
      s0(i) := mux4(
        sh(1, 0),
        x(i),
        if (i < 31) x(i + 1) else fill,
        if (i < 30) x(i + 2) else fill,
        if (i < 29) x(i + 3) else fill,
      )
    }
    val s1 = Wire(Vec(32, Bool()))
    for (i <- 0 until 32) {
      s1(i) := mux4(
        sh(3, 2),
        s0(i),
        if (i < 28) s0(i + 4) else fill,
        if (i < 24) s0(i + 8) else fill,
        if (i < 20) s0(i + 12) else fill,
      )
    }
    dontTouch(s0)
    dontTouch(s1)
    VecInit((0 until 32).map { i =>
      Mux(sh(4), if (i < 16) s1(i + 16) else fill, s1(i))
    }).asUInt
  }

  val alt = WireDefault(0.U(p.XLEN.W))
  switch(io.op) {
    is(AluOp.sll)(alt  := leftShift(io.a))
    is(AluOp.slt)(alt  := (io.a.asSInt < io.b.asSInt).asUInt)
    is(AluOp.sltu)(alt := io.a < io.b)
    is(AluOp.xor)(alt  := io.a ^ io.b)
    is(AluOp.srl)(alt  := rightShift(io.a, false.B))
    is(AluOp.sra)(alt  := rightShift(io.a, io.a(31)))
    is(AluOp.or)(alt   := io.a | io.b)
    is(AluOp.and)(alt  := io.a & io.b)
  }

  val result = Mux(isAddSub, sum, alt)
  io.result := result
  io.equal  := io.a === io.b
  io.lt     := io.a.asSInt < io.b.asSInt
  io.ltu    := io.a < io.b
}
