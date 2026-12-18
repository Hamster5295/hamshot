package hamshot.utils

import chisel3._
import chisel3.util._

object CoreUtils {
  def wrapAdd(x: UInt, y: UInt, width: Int): UInt = (x + y)(width - 1, 0)

  def branchTaken(funct3: UInt, eq: Bool, lt: Bool, ltu: Bool): Bool = {
    val valid = funct3(2) || !funct3(1)
    val base  = Mux(funct3(2), Mux(funct3(1), ltu, lt), eq)
    valid && (base =/= funct3(0))
  }
}
