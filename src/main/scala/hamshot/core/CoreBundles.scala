package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.rob.RobConfig

/** Complete branch-mispredict redirect payload. */
class BranchFlushPayload(implicit p: HamshotParameter) extends Bundle {
  val idx      = UInt(RobConfig.IdxWidth.W)
  val target   = UInt(32.W)
  val pc       = UInt(32.W)
  val taken    = Bool()
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val rasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
  val kind     = UInt(2.W)
}
