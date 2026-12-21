package hamshot

import chisel3._
import chisel3.util._
import hamshot.biu._
import hamshot.cache.MemorySubsystem
import hamshot.core.csr.InterruptInputs

/**
  * Chip-level top: HamshotCore + PMA/L1 caches + selected BIU.
  *
  * The concrete BIU type is determined by the generic parameter `T` and its
  * bus parameter type `P`. The external memory interface is exposed directly
  * through `HamshotIO`.
  */
class HamshotIO[P <: BiuParameters](implicit p: HamshotParameters[P])
    extends Bundle {
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
  val biu: P#ExternalIO = p.Biu.makeExternalIO()
}

class Hamshot[T <: Biu[P], P <: BiuParameters](
    biuGen: HamshotParameters[P] => T,
)(implicit p: HamshotParameters[P])
    extends Module {
  val io = IO(new HamshotIO[P])

  val core = Module(new HamshotCore()(p))
  val mem  = Module(new MemorySubsystem()(p))

  core.io.imem <> mem.io.imem
  core.io.dmem <> mem.io.dmem
  core.io.hartId := p.HartId.U(32.W)
  core.io.ptw <> mem.io.ptw
  mem.io.iSnoop.valid      := false.B
  mem.io.iSnoop.bits.addr  := 0.U
  mem.io.dSnoop.valid      := false.B
  mem.io.dSnoop.bits.addr  := 0.U
  mem.io.ifetchFlush       := core.io.ifetchFlush
  core.io.ifetchFlushReady := mem.io.ifetchFlushReady
  core.io.cacheMaint <> mem.io.maint
  core.io.cacheMaintDone := mem.io.maintDone
  core.io.icacheStats    := mem.io.iStats
  core.io.dcacheStats    := mem.io.dStats
  core.io.interrupts <> io.interrupts

  val biu = Module(biuGen(p))
  for (i <- 0 until Biu.ClientCount) {
    mem.io.biu(i) <> biu.io.clients(i)
  }
  biu.externalIo <> io.biu

  if (p.Sim) {
    io.sim.get := core.io.sim.get
  }
}
