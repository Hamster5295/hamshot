package hamshot.soc

import chisel3._
import chisel3.util._
import hamshot._
import hamshot.biu._
import hamshot.cache.L2Cache
import hamshot.cache.MemorySubsystem
import hamshot.core.InterruptInputs

/**
  * Dual-core Hamshot system with private coherent L1 caches and a shared L2.
  *
  * Both cores are elaborated from the same configuration. Only HartId and the
  * coherent L1 policy (write-through, no-write-allocate) are derived per core;
  * the default L1 geometry, PMA and ISA settings are identical. L2 is the point
  * of coherence and has one external bus master. Platform devices such as
  * CLINT/PLIC/UART live outside this module on the external bus, with their
  * accesses routed through the uncached paths.
  */
class HamshotDualIO(implicit p: HamshotParameter) extends Bundle {
  val interrupts = Input(Vec(2, new InterruptInputs))
  val sim        = if (p.Sim) Some(Output(Vec(2, new SimPort))) else None
  val biu        =
    if (p.BiuKind == "simple") Some(new SimpleBiuBusIO) else None
  val axi =
    if (p.BiuKind == "axi") Some(new AxiMasterIO) else None
}

class HamshotDual(implicit p: HamshotParameter) extends Module {
  val io = IO(new HamshotDualIO)

  require(
    p.L1Cache.I.LineBytes == p.L2Cache.LineBytes &&
      p.L1Cache.D.LineBytes == p.L2Cache.LineBytes,
    "dual-core coherent L1 and shared L2 must use the same line size",
  )
  require(p.L1Cache.I.LineBytes == p.L1Cache.D.LineBytes)

  private val coherentL1D =
    p.L1Cache.D.copy(WriteThrough = true, WriteAllocate = false)
  private val coherentL1 = p.L1Cache.copy(D = coherentL1D)
  private val coreParam  = p.copy(L1Cache = coherentL1)

  private val cores = (0 until 2).map(_ => Module(new HamshotCore()(coreParam)))
  private val mems  = (0 until 2).map(_ =>
    Module(new MemorySubsystem()(coreParam)),
  )
  private val l2 = Module(new L2Cache)

  for (i <- 0 until 2) {
    cores(i).io.imem <> mems(i).io.imem
    cores(i).io.dmem <> mems(i).io.dmem
    cores(i).io.ptw <> mems(i).io.ptw
    cores(i).io.hartId := i.U

    mems(i).io.ifetchFlush       := cores(i).io.ifetchFlush
    cores(i).io.ifetchFlushReady := mems(i).io.ifetchFlushReady
    cores(i).io.cacheMaint <> mems(i).io.maint
    cores(i).io.cacheMaintDone := mems(i).io.maintDone
    cores(i).io.icacheStats    := mems(i).io.iStats
    cores(i).io.dcacheStats    := mems(i).io.dStats
    cores(i).io.interrupts <> io.interrupts(i)

    if (p.Sim) {
      io.sim.get(i) := cores(i).io.sim.get
    }

    // Coherent cache clients: L2 port order I0, D0, I1, D1.
    mems(i).io.biu(Biu.IcacheClient) <> l2.io.clients(2 * i)
    mems(i).io.biu(Biu.DcacheClient) <> l2.io.clients(2 * i + 1)
    mems(i).io.biu(Biu.PtwClient) <> l2.io.clients(4 + i)

    mems(i).io.iSnoop <> l2.io.snoop(2 * i)
    mems(i).io.dSnoop <> l2.io.snoop(2 * i + 1)
  }

  // Shared external bus: L2 lower port plus the four uncached core paths.
  private val busArb = Module(new BiuClientArbiter(5))
  l2.io.biu <> busArb.io.in(0)
  busArb.io.in(1) <> mems(0).io.biu(Biu.IUncachedClient)
  busArb.io.in(2) <> mems(0).io.biu(Biu.DUncachedClient)
  busArb.io.in(3) <> mems(1).io.biu(Biu.IUncachedClient)
  busArb.io.in(4) <> mems(1).io.biu(Biu.DUncachedClient)

  private val biu: Biu = p.BiuKind match {
    case "axi" => Module(new AxiBiu)
    case _     => Module(new SimpleBiu)
  }
  biu.io.clients(0) <> busArb.io.out
  for (i <- 1 until Biu.ClientCount) {
    biu.io.clients(i).req.valid   := false.B
    biu.io.clients(i).req.bits    := 0.U.asTypeOf(new BiuRequest)
    biu.io.clients(i).wdata.valid := false.B
    biu.io.clients(i).wdata.bits  := 0.U.asTypeOf(new BiuWriteData)
    biu.io.clients(i).resp.ready  := false.B
  }

  if (p.BiuKind == "simple") {
    val sio = biu.asInstanceOf[SimpleBiu].io.asInstanceOf[SimpleBiuIO]
    sio.bus <> io.biu.get
  } else {
    val aio = biu.asInstanceOf[AxiBiu].io.asInstanceOf[AxiBiuIO]
    aio.axi <> io.axi.get
  }
}
