package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RegWrite(implicit p: HamshotParameter) extends Bundle {
  val addr = UInt(p.PhysWidth.W)
  val data = UInt(32.W)
}

class PhysicalRegFileIO(implicit p: HamshotParameter) extends Bundle {
  val readAddr = Input(Vec(if (p.ExtF) 6 else 5, UInt(p.PhysWidth.W)))
  val readData = Output(Vec(readAddr.size, UInt(32.W)))
  val write    = Input(Vec(3, Valid(new RegWrite)))
  val draining = Output(Bool())
}

/** Read addresses come from registered issue IDs. Writes at edge N are
  * visible to consumers executing in cycle N+1. Only the two execute lanes
  * and an ordered load response can produce data in the same cycle.
  *
  * A collision defers a write, forwarding its result to readers until then.
  * When a deferred write and another load coincide, stall both execute lanes
  * for one cycle to drain them. Flushes never discard an older producer.
  */
class PhysicalRegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new PhysicalRegFileIO)

  val Seq(first, second, load) = io.write.toSeq
  val deferred                 = RegInit(0.U.asTypeOf(Valid(new RegWrite)))
  io.draining := deferred.valid
  val port0 = Mux(deferred.valid, deferred, Mux(first.valid, first, load))
  val port1 = Mux(
    deferred.valid,
    Mux(load.valid, load, Mux(first.valid, first, second)),
    Mux(first.valid && load.valid, load, second),
  )
  deferred.valid :=
    first.valid && (deferred.valid || load.valid) && second.valid
  deferred.bits := second.bits
  if (p.Sim) {
    assert(
      !(deferred.valid && load.valid && (first.valid || second.valid)),
      "writeback queue overflow",
    )
    for (w <- io.write) when(w.valid)(assert(w.bits.addr =/= 0.U))
    when(port0.valid && port1.valid) {
      assert(port0.bits.addr =/= port1.bits.addr)
    }
  }

  val ports  = Seq(port0, port1)
  val values = if (p.Fpga) {
    // Each write port owns a 1W distributed RAM. A one-bit live value table
    // selects the bank without resetting or copying the wide arrays.
    val banks = ports.map { w =>
      val mem = Mem(p.PhysCount, UInt(32.W))
      when(w.valid)(mem.write(w.bits.addr, w.bits.data))
      mem
    }
    val latest                        = Reg(UInt(p.PhysCount.W))
    def writeMask(w: Valid[RegWrite]) =
      Mux(w.valid, UIntToOH(w.bits.addr, p.PhysCount), 0.U)
    latest := (latest & ~writeMask(port0)) | writeMask(port1)
    io.readAddr.map(a => Mux(latest(a), banks(1).read(a), banks(0).read(a)))
  } else {
    // A single array avoids duplicating storage in standard-cell synthesis.
    val mem = Mem(p.PhysCount, UInt(32.W))
    ports.foreach(w => when(w.valid)(mem.write(w.bits.addr, w.bits.data)))
    io.readAddr.map(a => mem.read(a))
  }
  for (i <- io.readAddr.indices) {
    val a = io.readAddr(i)
    io.readData(i) := Mux(
      a === 0.U,
      0.U,
      Mux(
        deferred.valid && deferred.bits.addr === a,
        deferred.bits.data,
        values(i),
      ),
    )
  }
}
