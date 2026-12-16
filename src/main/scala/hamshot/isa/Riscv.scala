package hamshot.isa

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

object AluOp extends ChiselEnum {
  val add, sub, sll, slt, sltu, xor, srl, sra, or, and = Value
}

object OpClass extends ChiselEnum {
  val lui, auipc, jal, jalr, branch, load, store, alu, mdu, csr, system, fp =
    Value
}

object FpOp extends ChiselEnum {
  val add, sub, mul, div, sqrt       = Value
  val sgnj, sgnjn, sgnjx             = Value
  val min, max                       = Value
  val eq, lt, le, fclass             = Value
  val fmvXW, fmvWX                   = Value
  val fcvtW, fcvtWU, fcvtSW, fcvtSWU = Value
  val fmadd, fmsub, fnmsub, fnmadd   = Value
}

object SystemOp extends ChiselEnum {
  val none, ecall, ebreak, mret, wfi, fence, fencei = Value
}

object TrapCause {
  val InstructionAddressMisaligned = 0
  val InstructionAccessFault       = 1
  val IllegalInstruction           = 2
  val Breakpoint                   = 3
  val LoadAddressMisaligned        = 4
  val LoadAccessFault              = 5
  val StoreAddressMisaligned       = 6
  val StoreAccessFault             = 7
  val EcallFromM                   = 11
}

class DecodeInfo(implicit p: HamshotParameter) extends Bundle {
  val legal    = Bool()
  val opClass  = OpClass()
  val aluOp    = AluOp()
  val systemOp = SystemOp()
  val rd       = UInt(5.W)
  val rs1      = UInt(5.W)
  val rs2      = UInt(5.W)
  val csrAddr  = UInt(12.W)
  val funct3   = UInt(3.W)
  val imm      = UInt(p.XLEN.W)
  val useRs1   = Bool()
  val useRs2   = Bool()
  val useImm   = Bool()
  val writeRd  = Bool()

  val fpOp      = FpOp()
  val rs3       = UInt(5.W)
  val rm        = UInt(3.W)
  val rmUsed    = Bool()
  val useFpRs1  = Bool()
  val useFpRs2  = Bool()
  val useFpRs3  = Bool()
  val writeFpRd = Bool()
}
