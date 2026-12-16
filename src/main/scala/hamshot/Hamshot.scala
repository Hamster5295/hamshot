package hamshot

import chisel3._
import hamshot.core.InterruptInputs

/** Chip-level core interface with the same port contracts as [[HamshotCoreIO]]. */
class HamshotIO(implicit p: HamshotParameter) extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
}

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
