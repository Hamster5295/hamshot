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
  val alt      = WireDefault(0.U(p.XLEN.W))
  switch(io.op) {
    is(AluOp.sll)(alt  := io.a << io.b(log2Ceil(p.XLEN) - 1, 0))
    is(AluOp.slt)(alt  := (io.a.asSInt < io.b.asSInt).asUInt)
    is(AluOp.sltu)(alt := io.a < io.b)
    is(AluOp.xor)(alt  := io.a ^ io.b)
    is(AluOp.srl)(alt  := io.a >> io.b(log2Ceil(p.XLEN) - 1, 0))
    is(AluOp.sra)(alt  :=
      (io.a.asSInt >> io.b(log2Ceil(p.XLEN) - 1, 0)).asUInt)
    is(AluOp.or)(alt  := io.a | io.b)
    is(AluOp.and)(alt := io.a & io.b)
  }

  val result = Mux(isAddSub, sum, alt)
  io.result := result
  io.equal  := io.a === io.b
  io.lt     := io.a.asSInt < io.b.asSInt
  io.ltu    := io.a < io.b
}
