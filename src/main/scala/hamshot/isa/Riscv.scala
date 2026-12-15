package hamshot.isa

import chisel3._
import chisel3.util._

object AluOp extends ChiselEnum {
  val add, sub, sll, slt, sltu, xor, srl, sra, or, and = Value
}

object OpClass extends ChiselEnum {
  val lui, auipc, jal, jalr, branch, load, store, alu, mdu, csr, system = Value
}

object SystemOp extends ChiselEnum {
  val none, ecall, ebreak, mret, wfi, fence, fencei = Value
}

class DecodeInfo extends Bundle {
  val legal    = Bool()
  val opClass  = OpClass()
  val aluOp    = AluOp()
  val systemOp = SystemOp()
  val rd       = UInt(5.W)
  val rs1      = UInt(5.W)
  val rs2      = UInt(5.W)
  val csrAddr  = UInt(12.W)
  val funct3   = UInt(3.W)
  val imm      = UInt(32.W)
  val useRs1   = Bool()
  val useRs2   = Bool()
  val useImm   = Bool()
  val writeRd  = Bool()
}

class DecodeIO extends Bundle {
  val inst = Input(UInt(32.W))
  val info = Output(new DecodeInfo)
}
