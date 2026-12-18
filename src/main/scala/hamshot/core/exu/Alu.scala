package hamshot.core.exu

import chisel3._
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
    val s0 = (0 until 32).map { i =>
      mux4(
        sh(1, 0),
        x(i),
        if (i >= 1) x(i - 1) else false.B,
        if (i >= 2) x(i - 2) else false.B,
        if (i >= 3) x(i - 3) else false.B,
      )
    }
    val s1 = (0 until 32).map { i =>
      mux4(
        sh(3, 2),
        s0(i),
        if (i >= 4) s0(i - 4) else false.B,
        if (i >= 8) s0(i - 8) else false.B,
        if (i >= 12) s0(i - 12) else false.B,
      )
    }
    VecInit((0 until 32).map { i =>
      Mux(sh(4), if (i >= 16) s1(i - 16) else false.B, s1(i))
    }).asUInt
  }
  def rightShift(x: UInt, fill: Bool): UInt = {
    val s0 = (0 until 32).map { i =>
      mux4(
        sh(1, 0),
        x(i),
        if (i < 31) x(i + 1) else fill,
        if (i < 30) x(i + 2) else fill,
        if (i < 29) x(i + 3) else fill,
      )
    }
    val s1 = (0 until 32).map { i =>
      mux4(
        sh(3, 2),
        s0(i),
        if (i < 28) s0(i + 4) else fill,
        if (i < 24) s0(i + 8) else fill,
        if (i < 20) s0(i + 12) else fill,
      )
    }
    VecInit((0 until 32).map { i =>
      Mux(sh(4), if (i < 16) s1(i + 16) else fill, s1(i))
    }).asUInt
  }

  def mux4w(
      sel: UInt,
      a0:  UInt,
      a1:  UInt,
      a2:  UInt,
      a3:  UInt,
  ): UInt = Mux(sel(1), Mux(sel(0), a3, a2), Mux(sel(0), a1, a0))

  val sllRes  = leftShift(io.a)
  val srlRes  = rightShift(io.a, false.B)
  val sraRes  = rightShift(io.a, io.a(31))
  val sltRes  = Mux(io.a.asSInt < io.b.asSInt, 1.U(p.XLEN.W), 0.U)
  val sltuRes = Mux(io.a < io.b, 1.U(p.XLEN.W), 0.U)
  val xorRes  = io.a ^ io.b
  val orRes   = io.a | io.b
  val andRes  = io.a & io.b

  val opBits = io.op.asUInt
  val alt0   = Mux(opBits(0), sltRes, sllRes)
  val alt1   = mux4w(opBits(1, 0), sltuRes, xorRes, srlRes, sraRes)
  val alt2   = Mux(opBits(1), 0.U(p.XLEN.W), Mux(opBits(0), andRes, orRes))
  val alt    = mux4w(opBits(3, 2), alt0, alt1, alt2, 0.U(p.XLEN.W))
  val result = Mux(isAddSub, sum, alt)
  io.result := result
  io.equal  := io.a === io.b
  io.lt     := io.a.asSInt < io.b.asSInt
  io.ltu    := io.a < io.b
}
