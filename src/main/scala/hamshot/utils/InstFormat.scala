package hamshot.utils

import chisel3._
import chisel3.util._

object InstFormat {
  def iType(imm: UInt, src: UInt, f3: UInt, dst: UInt, opcode: UInt): UInt =
    Cat(imm(11, 0), src, f3, dst, opcode)

  def rType(
      funct7: UInt,
      src2:   UInt,
      src1:   UInt,
      f3:     UInt,
      dst:    UInt,
      opcode: UInt,
  ): UInt = Cat(funct7, src2, src1, f3, dst, opcode)

  def sType(
      imm:    UInt,
      src2:   UInt,
      src1:   UInt,
      f3:     UInt,
      opcode: UInt,
  ): UInt = Cat(imm(11, 5), src2, src1, f3, imm(4, 0), opcode)

  def bType(
      imm:    UInt,
      src2:   UInt,
      src1:   UInt,
      f3:     UInt,
      opcode: UInt,
  ): UInt = Cat(
    imm(12),
    imm(10, 5),
    src2,
    src1,
    f3,
    imm(4, 1),
    imm(11),
    opcode,
  )

  def jType(imm: UInt, dst: UInt, opcode: UInt): UInt = Cat(
    imm(20),
    imm(10, 1),
    imm(11),
    imm(19, 12),
    dst,
    opcode,
  )
}
