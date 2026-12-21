package hamshot.core.lsu

import chisel3._
import hamshot.HamshotParameters

/** Common interface for the cacheless and pipelined-cache LSU implementations. */
abstract class LsuBase(implicit p: HamshotParameters) extends Module {
  val io: LsuIO
}
