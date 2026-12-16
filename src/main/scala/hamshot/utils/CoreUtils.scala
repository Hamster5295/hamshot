package hamshot.utils

import chisel3._
import chisel3.util._

object CoreUtils {
  def wrapAdd(x: UInt, y: UInt, width: Int): UInt = (x + y)(width - 1, 0)

  def branchTaken(funct3: UInt, eq: Bool, lt: Bool, ltu: Bool): Bool = {
    val result = WireDefault(false.B)
    switch(funct3) {
      is("b000".U)(result := eq)
      is("b001".U)(result := !eq)
      is("b100".U)(result := lt)
      is("b101".U)(result := !lt)
      is("b110".U)(result := ltu)
      is("b111".U)(result := !ltu)
    }
    result
  }
}
