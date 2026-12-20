package hamshot.utils

import chisel3._
import chisel3.util._
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass

object CoreUtils {
  def wrapAdd(x: UInt, y: UInt, width: Int): UInt = (x + y)(width - 1, 0)

  def mergeBytes(old: UInt, data: UInt, strb: UInt): UInt = {
    val bytes = (0 until 4).map { i =>
      Mux(strb(i), data(8 * i + 7, 8 * i), old(8 * i + 7, 8 * i))
    }
    Cat(bytes(3), bytes(2), bytes(1), bytes(0))
  }

  def usesFpState(info: DecodeInfo): Bool =
    info.opClass === OpClass.fp || info.writeFpRd ||
      info.useFpRs1 || info.useFpRs2 || info.useFpRs3

  def isCtrlClass(op: OpClass.Type): Bool =
    op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr

  def pcPlus2(x: UInt): UInt = (x + 2.U)(31, 0)

  def pcPlus4(x: UInt): UInt = (x + 4.U)(31, 0)

  def alignedNext(x: UInt): UInt =
    Cat((x(31, 3) + 1.U)(28, 0), 0.U(3.W))

  def branchTaken(funct3: UInt, eq: Bool, lt: Bool, ltu: Bool): Bool = {
    val valid = funct3(2) || !funct3(1)
    val base  = Mux(funct3(2), Mux(funct3(1), ltu, lt), eq)
    valid && (base =/= funct3(0))
  }
}
