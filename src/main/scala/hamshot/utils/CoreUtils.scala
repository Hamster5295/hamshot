package hamshot.utils

import chisel3._
import chisel3.util._

object CoreUtils {
  def wrapAdd(x: UInt, y: UInt, width: Int): UInt = (x + y)(width - 1, 0)

  def mergeBytes(old: UInt, data: UInt, strb: UInt): UInt = {
    val bytes = (0 until 4).map { i =>
      Mux(strb(i), data(8 * i + 7, 8 * i), old(8 * i + 7, 8 * i))
    }
    Cat(bytes(3), bytes(2), bytes(1), bytes(0))
  }

  def branchTaken(funct3: UInt, eq: Bool, lt: Bool, ltu: Bool): Bool = {
    val valid = funct3(2) || !funct3(1)
    val base  = Mux(funct3(2), Mux(funct3(1), ltu, lt), eq)
    valid && (base =/= funct3(0))
  }
}
