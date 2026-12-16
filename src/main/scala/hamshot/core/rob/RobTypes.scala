package hamshot.core.rob

import chisel3._
import chisel3.util._
import chisel3.util.log2Ceil
import hamshot.HamshotParameter
import hamshot.isa.DecodeInfo

object RobConfig {
  val Depth      = 32
  val IdxWidth   = log2Ceil(Depth)
  val CountWidth = IdxWidth + 1
  val PtrWidth   = IdxWidth
}

/** Resolved source operand: `value` is valid when `ready` is high or `tag` names a pending producer. */
class SourceInfo extends Bundle {
  val ready = Bool()
  val value = UInt(32.W)
  val tag   = UInt(RobConfig.IdxWidth.W)
}

/** Single-cycle ROB completion event; store fields are valid when `store` is set. */
class Completion extends Bundle {
  val valid  = Bool()
  val idx    = UInt(RobConfig.IdxWidth.W)
  val result = UInt(32.W)
  val nextPc = UInt(32.W)
  val exc    = Bool()
  val cause  = UInt(6.W)
  val tval   = UInt(32.W)
  val store  = Bool()
  val stAddr = UInt(32.W)
  val stData = UInt(32.W)
  val stStrb = UInt(4.W)
  val stEff  = UInt(32.W)
  val fflags = UInt(5.W)
  val taken  = Bool()
}

/** Reorder-buffer entry. `issued` prevents duplicate issue; `done` means result/exception is final. */
class RobEntry(implicit p: HamshotParameter) extends Bundle {
  val valid  = Bool()
  val done   = Bool()
  val issued = Bool()

  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val raw  = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val src1Ready = Bool()
  val src2Ready = Bool()
  val src1Val   = UInt(32.W)
  val src2Val   = UInt(32.W)
  val src1Tag   = UInt(RobConfig.IdxWidth.W)
  val src2Tag   = UInt(RobConfig.IdxWidth.W)

  val fpSrc1Ready = Bool()
  val fpSrc2Ready = Bool()
  val fpSrc3Ready = Bool()
  val fpSrc1Val   = UInt(32.W)
  val fpSrc2Val   = UInt(32.W)
  val fpSrc3Val   = UInt(32.W)
  val fpSrc1Tag   = UInt(RobConfig.IdxWidth.W)
  val fpSrc2Tag   = UInt(RobConfig.IdxWidth.W)
  val fpSrc3Tag   = UInt(RobConfig.IdxWidth.W)

  val result = UInt(32.W)
  val fflags = UInt(5.W)
  val nextPc = UInt(32.W)
  val taken  = Bool()

  val exc   = Bool()
  val cause = UInt(6.W)
  val tval  = UInt(32.W)

  val store     = Bool()
  val stAddr    = UInt(32.W)
  val stData    = UInt(32.W)
  val stStrb    = UInt(4.W)
  val stEffAddr = UInt(32.W)

  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)

  val predTaken    = Bool()
  val predTarget   = UInt(32.W)
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
}

class RatEntry extends Bundle {
  val valid = Bool()
  val id    = UInt(RobConfig.IdxWidth.W)
}
