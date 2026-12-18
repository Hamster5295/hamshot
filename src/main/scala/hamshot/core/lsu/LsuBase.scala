package hamshot.core.lsu

import chisel3._
import hamshot.HamshotParameter

/** Common interface for the cacheless and pipelined-cache LSU implementations. */
abstract class LsuBase(implicit p: HamshotParameter) extends Module {
  val io: LsuIO
}
