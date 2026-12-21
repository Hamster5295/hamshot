package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.rob.RobConfig

/** Complete branch-mispredict redirect payload. */
class BranchFlushPayload(implicit p: HamshotParameters[_]) extends Bundle {
  val idx      = UInt(RobConfig.IdxWidth.W)
  val target   = UInt(32.W)
  val pc       = UInt(32.W)
  val taken    = Bool()
  val bhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val rasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
  val kind     = UInt(2.W)
}

/** PC-only redirect event. */
class PcRedirect extends Bundle {
  val pc = UInt(32.W)
}

/** Commit-time architectural side effects fed back to CSR state. */
class CommitEffects extends Bundle {
  val fpDirty    = Bool()
  val fpFlags    = Valid(UInt(5.W))
  val instRetire = UInt(2.W)
}

/** CSR state fields consumed by the frontend. */
class FrontendCsrView extends Bundle {
  val mstatusFS = UInt(2.W)
  val frm       = UInt(3.W)
  val priv      = UInt(2.W)
  val irqValid  = Bool()
}

/** CSR context required by the MMU. */
class MmuCsrContext extends Bundle {
  val priv    = UInt(2.W)
  val satp    = UInt(32.W)
  val mstatus = UInt(32.W)
}

/** Completed sfence.vma request payload. */
class SfenceEvent extends Bundle {
  val va   = UInt(32.W)
  val asid = UInt(9.W)
}
