package hamshot

import chisel3._

/** Top-level wrapper; all ports follow the contracts in [[HamshotCoreIO]]. */
class Hamshot(implicit p: HamshotParameter) extends Module {
  val io = IO(new HamshotIO)

  val core = Module(new HamshotCore)

  core.io.imem <> io.imem
  core.io.dmem <> io.dmem
  core.io.interrupts <> io.interrupts
  if (p.Sim) {
    io.sim.get := core.io.sim.get
  }
}
