package hamshot.core.rob

import chisel3._
import chisel3.util._
import chisel3.util.log2Ceil
import hamshot.HamshotParameter
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass

object RobConfig {
  val Depth      = 16
  val IdxWidth   = log2Ceil(Depth)
  val CountWidth = IdxWidth + 1
  val PtrWidth   = IdxWidth
  val TagWidth   = IdxWidth
}

/** Resolved source operand descriptor; `tag` names a pending producer when `mapped`. */
class SourceInfo extends Bundle {
  val ready  = Bool()
  val mapped = Bool()
  val tag    = UInt(RobConfig.TagWidth.W)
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

/** Snapshot assembled for the execution stage; never stored as a whole. */
class RobEntry(implicit p: HamshotParameter) extends Bundle {
  val valid  = Bool()
  val done   = Bool()
  val issued = Bool()

  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val src1Ready = Bool()
  val src2Ready = Bool()
  val src1Val   = UInt(32.W)
  val src2Val   = UInt(32.W)
  val src1Tag   = UInt(RobConfig.TagWidth.W)
  val src2Tag   = UInt(RobConfig.TagWidth.W)

  val fpSrc1Ready = Bool()
  val fpSrc2Ready = Bool()
  val fpSrc3Ready = Bool()
  val fpSrc1Val   = UInt(32.W)
  val fpSrc2Val   = UInt(32.W)
  val fpSrc3Val   = UInt(32.W)
  val fpSrc1Tag   = UInt(RobConfig.TagWidth.W)
  val fpSrc2Tag   = UInt(RobConfig.TagWidth.W)
  val fpSrc3Tag   = UInt(RobConfig.TagWidth.W)

  val result = UInt(32.W)
  val fflags = UInt(5.W)
  val taken  = Bool()

  val exc   = Bool()
  val cause = UInt(6.W)

  val store      = Bool()
  val targetAddr = UInt(32.W)
  val stStrb     = UInt(4.W)

  val predTaken    = Bool()
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

/** Allocation payload written once into the decode, issue, branch and value tables. */
class AllocEntry(implicit p: HamshotParameter) extends Bundle {
  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val src1Ready  = Bool()
  val src2Ready  = Bool()
  val src1Mapped = Bool()
  val src2Mapped = Bool()
  val src1Tag    = UInt(RobConfig.TagWidth.W)
  val src2Tag    = UInt(RobConfig.TagWidth.W)

  val fpSrc1Ready  = Bool()
  val fpSrc2Ready  = Bool()
  val fpSrc3Ready  = Bool()
  val fpSrc1Mapped = Bool()
  val fpSrc2Mapped = Bool()
  val fpSrc3Mapped = Bool()
  val fpSrc1Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc2Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc3Tag    = UInt(RobConfig.TagWidth.W)

  val exc           = Bool()
  val cause         = UInt(6.W)
  val initialResult = UInt(32.W)

  val predTaken    = Bool()
  val predTarget   = UInt(32.W)
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

/** Hot scheduling/lifecycle state indexed by ROB id. */
class IssueEntry(implicit p: HamshotParameter) extends Bundle {
  val valid  = Bool()
  val done   = Bool()
  val issued = Bool()
  val exc    = Bool()
  val cause  = UInt(6.W)
  val taken  = Bool()
  val stStrb = UInt(4.W)

  val opClass  = OpClass()
  val funct3   = UInt(3.W)
  val useRs1   = Bool()
  val useRs2   = Bool()
  val useFpRs1 = Bool()
  val useFpRs2 = Bool()
  val useFpRs3 = Bool()

  val rs1 = UInt(5.W)
  val rs2 = UInt(5.W)
  val rs3 = UInt(5.W)

  val src1Ready  = Bool()
  val src2Ready  = Bool()
  val src1Mapped = Bool()
  val src2Mapped = Bool()
  val src1Tag    = UInt(RobConfig.TagWidth.W)
  val src2Tag    = UInt(RobConfig.TagWidth.W)

  val fpSrc1Ready  = Bool()
  val fpSrc2Ready  = Bool()
  val fpSrc3Ready  = Bool()
  val fpSrc1Mapped = Bool()
  val fpSrc2Mapped = Bool()
  val fpSrc3Mapped = Bool()
  val fpSrc1Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc2Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc3Tag    = UInt(RobConfig.TagWidth.W)

  val laneFast    = Bool()
  val laneCtrl    = Bool()
  val laneLoad    = Bool()
  val laneLsu     = Bool()
  val laneMduFast = Bool()
  val laneMduSlow = Bool()
  val laneFp      = Bool()
  val laneSerial  = Bool()

}

/** Cold instruction/decode payload indexed by ROB id. */
class DecodeEntry(implicit p: HamshotParameter) extends Bundle {
  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo
}

/** Cold branch-prediction metadata indexed by ROB id. */
class BranchMetaEntry(implicit p: HamshotParameter) extends Bundle {
  val predTarget   = UInt(32.W)
  val predTaken    = Bool()
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

/** Per-id completed result payload. */
class ValueEntry extends Bundle {
  val result = UInt(32.W)
  val target = UInt(32.W)
  val fflags = UInt(5.W)
}

/** Narrow architectural/commit view of one ROB entry. */
class CommitEntry(implicit p: HamshotParameter) extends Bundle {
  val valid  = Bool()
  val done   = Bool()
  val exc    = Bool()
  val cause  = UInt(6.W)
  val taken  = Bool()
  val stStrb = UInt(4.W)

  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val result       = UInt(32.W)
  val compTarget   = UInt(32.W)
  val initTarget   = UInt(32.W)
  val fflags       = UInt(5.W)
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)

  val src1Ready   = Bool()
  val src2Ready   = Bool()
  val fpSrc1Ready = Bool()
  val fpSrc2Ready = Bool()
  val fpSrc3Ready = Bool()
}

class RatEntry extends Bundle {
  val valid = Bool()
  val id    = UInt(RobConfig.IdxWidth.W)
}

/**
  * Compact store-forwarding view of one ROB entry. `valid` is already qualified
  * with completion and store opClass so the LSU scan only compares addresses.
  */
class StoreViewEntry extends Bundle {
  val valid      = Bool()
  val targetAddr = UInt(32.W)
  val result     = UInt(32.W)
  val stStrb     = UInt(4.W)
}

/** Narrow view of the ROB head used by the LSU store-commit path. */
class HeadStoreView extends Bundle {
  val ready      = Bool()
  val targetAddr = UInt(32.W)
  val result     = UInt(32.W)
  val stStrb     = UInt(4.W)
}
