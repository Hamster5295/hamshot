package hamshot

import chisel3._

class Hamshot(implicit p: HamshotParameter) extends Module {
  val io = IO(new HamshotIO)

  if (p.dualIssue) {
    val core = Module(new DualCore)
    core.io.imem <> io.imem
    core.io.dmem <> io.dmem
    core.io.interrupts <> io.interrupts
    io.sim   := core.io.sim
    io.state := core.io.state
    io.stats := core.io.stats
  } else {
    val core = Module(new Core)
    core.io.imem <> io.imem
    core.io.dmem <> io.dmem
    core.io.interrupts <> io.interrupts
    io.sim   := core.io.sim
    io.state := core.io.state
    io.stats := core.io.stats
  }
}
