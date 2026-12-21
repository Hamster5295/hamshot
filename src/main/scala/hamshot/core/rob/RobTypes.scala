package hamshot.core.rob

import chisel3._
import chisel3.util._
import chisel3.util.log2Ceil
import hamshot.HamshotParameters
import hamshot.isa.DecodeInfo

object RobConfig {
  val Depth      = 32
  val IdxWidth   = log2Ceil(Depth)
  val CountWidth = IdxWidth + 1
  val PtrWidth   = IdxWidth
}

/** Single-cycle completion. Only taken control transfers supply a next PC. */
class Completion(implicit p: HamshotParameters[_]) extends Bundle {
  val valid      = Bool()
  val idx        = UInt(RobConfig.IdxWidth.W)
  val pd         = UInt(p.PhysWidth.W)
  val result     = UInt(32.W)
  val nextPc     = UInt(32.W)
  val predTarget = Bool()
  val exc        = Bool()
  val cause      = UInt(6.W)
  val tval       = UInt(32.W)
  val fflags     = UInt(5.W)
  val taken      = Bool()
}

/** Decoded payload written once at dispatch. Data operands live only in the PRF. */
class DispatchEntry(implicit p: HamshotParameters[_]) extends Bundle {
  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val tval  = UInt(32.W)
  val exc   = Bool()
  val cause = UInt(6.W)

  val targetAddr = UInt(32.W)

  val predTaken    = Bool()
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

class RenameRecord(implicit p: HamshotParameters[_]) extends Bundle {
  val rd  = UInt(p.ArchWidth.W)
  val pd  = UInt(p.PhysWidth.W)
  val old = UInt(p.PhysWidth.W)
}

/** Physical source addresses follow the selected instruction into execute. */
class IssueToken(implicit p: HamshotParameters[_]) extends Bundle {
  val idx   = UInt(RobConfig.IdxWidth.W)
  val pd    = UInt(p.PhysWidth.W)
  val src   = Vec(if (p.ExtF) 3 else 2, UInt(p.PhysWidth.W))
  val load  = Bool()
  val store = Bool()
  val mul   = Bool()
  val div   = Bool()
  val fp    = Bool()
}

class RetireEntry(implicit p: HamshotParameters[_]) extends DispatchEntry {
  val valid  = Bool()
  val done   = Bool()
  val result = UInt(32.W)
  val taken  = Bool()
  val fflags = UInt(5.W)
}

class ExecuteEntry(implicit p: HamshotParameters[_]) extends DispatchEntry {
  val src1Val = UInt(32.W)
  val src2Val = UInt(32.W)
  val src3Val = UInt(32.W)
}

/** Narrow view of the ROB head used by the LSU store-commit path. */
class HeadStoreView extends Bundle {
  val ready      = Bool()
  val targetAddr = UInt(32.W)
  val result     = UInt(32.W)
  val stStrb     = UInt(4.W)
}
