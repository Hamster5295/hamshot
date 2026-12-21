package hamshot

import chisel3._
import chisel3.util._
import hamshot.biu._
import hamshot.cache.MemorySubsystem
import hamshot.core.csr.InterruptInputs

/**
  * Chip-level top: HamshotCore + PMA/L1 caches + selected BIU.
  *
  * The external memory interface is selected at elaboration time by
  * HamshotParameters.BiuKind. The default "simple" variant exposes the
  * normalized Decoupled BIU interface; "axi" exposes an AXI4 master.
  */
class HamshotIO(implicit p: HamshotParameters) extends Bundle {
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
  val biu        =
    if (p.BiuKind == "simple") Some(new SimpleBiuBusIO) else None
  val axi =
    if (p.BiuKind == "axi") Some(new AxiMasterIO) else None
}

class Hamshot(implicit p: HamshotParameters) extends Module {
  val io = IO(new HamshotIO)

  val core = Module(new HamshotCore)
  val mem  = Module(new MemorySubsystem)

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

  val biu: Biu = p.BiuKind match {
    case "axi" => Module(new AxiBiu)
    case _     => Module(new SimpleBiu)
  }
  for (i <- 0 until Biu.ClientCount) {
    mem.io.biu(i) <> biu.io.clients(i)
  }

  if (p.BiuKind == "simple") {
    val sio = biu.asInstanceOf[SimpleBiu].io.asInstanceOf[SimpleBiuIO]
    sio.bus <> io.biu.get
  } else {
    val aio = biu.asInstanceOf[AxiBiu].io.asInstanceOf[AxiBiuIO]
    aio.axi <> io.axi.get
  }

  if (p.Sim) {
    io.sim.get := core.io.sim.get
  }
}
