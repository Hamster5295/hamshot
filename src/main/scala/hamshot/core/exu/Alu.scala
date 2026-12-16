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

  val result = WireDefault(0.U(p.XLEN.W))
  switch(io.op) {
    is(AluOp.add)(result  := io.a + io.b)
    is(AluOp.sub)(result  := io.a - io.b)
    is(AluOp.sll)(result  := io.a << io.b(log2Ceil(p.XLEN) - 1, 0))
    is(AluOp.slt)(result  := (io.a.asSInt < io.b.asSInt).asUInt)
    is(AluOp.sltu)(result := io.a < io.b)
    is(AluOp.xor)(result  := io.a ^ io.b)
    is(AluOp.srl)(result  := io.a >> io.b(log2Ceil(p.XLEN) - 1, 0))
    is(AluOp.sra)(result  :=
      (io.a.asSInt >> io.b(log2Ceil(p.XLEN) - 1, 0)).asUInt)
    is(AluOp.or)(result  := io.a | io.b)
    is(AluOp.and)(result := io.a & io.b)
  }

  io.result := result
  io.equal  := io.a === io.b
  io.lt     := io.a.asSInt < io.b.asSInt
  io.ltu    := io.a < io.b
}
