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
  val write    = Input(Vec(4, Valid(new RegWrite)))
  val fwd      = Input(Vec(2, Valid(new RegWrite)))
  val draining = Output(Bool())
}

/** Two single-write banks with a small pending-write queue. Up to two pending
  * writes are committed per cycle; the queue forwards to readers until its
  * entries reach the banks. Queue entries are ordered oldest first and keep
  * write data visible even when more than two producers finish together. */
class PhysicalRegFile(implicit p: HamshotParameter) extends Module {
  val io     = IO(new PhysicalRegFileIO)
  val qDepth = 3
  val queue  = RegInit(
    VecInit(Seq.fill(qDepth)(0.U.asTypeOf(Valid(new RegWrite)))),
  )

  val nCand = qDepth + 4
  val cand  = Wire(Vec(nCand, Valid(new RegWrite)))
  for (i <- 0 until qDepth) cand(i)     := queue(i)
  for (i <- 0 until 4) cand(qDepth + i) := io.write(i)
  val candValid = VecInit(cand.map(_.valid)).asUInt
  val firstOh   = PriorityEncoderOH(candValid)
  val remValid  = candValid & ~firstOh
  val secondOh  = PriorityEncoderOH(remValid)
  val port0     = Wire(Valid(new RegWrite))
  val port1     = Wire(Valid(new RegWrite))
  port0.valid := firstOh.orR
  port0.bits  := Mux1H(firstOh, cand.map(_.bits))
  port1.valid := secondOh.orR
  port1.bits  := Mux1H(secondOh, cand.map(_.bits))
  io.draining := PopCount(VecInit(queue.map(_.valid)).asUInt) >= 2.U
  if (p.Sim) {
    assert(
      PopCount(VecInit(queue.map(_.valid)).asUInt) <= qDepth.U,
      "writeback queue overflow",
    )
    for (w <- io.write) when(w.valid)(assert(w.bits.addr =/= 0.U))
    when(port0.valid && port1.valid) {
      assert(port0.bits.addr =/= port1.bits.addr)
    }
  }

  val remaining = candValid & ~firstOh & ~secondOh
  val prefix    = Wire(Vec(nCand + 1, UInt(3.W)))
  prefix(0) := 0.U
  for (k <- 0 until nCand) {
    prefix(k + 1) := prefix(k) + remaining(k)
  }
  if (p.Sim) assert(prefix(nCand) <= qDepth.U, "writeback queue overflow")
  val next = Wire(Vec(qDepth, Valid(new RegWrite)))
  for (r <- 0 until qDepth) {
    val oh = VecInit((0 until nCand).map(k =>
      if (k >= r + 2) remaining(k) && prefix(k) === r.U else false.B,
    )).asUInt
    next(r).valid := oh.orR
    next(r).bits  := Mux1H(oh, cand.map(_.bits))
  }
  queue := next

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
  // The draining hold guarantees at most one pending queue entry whenever
  // executed operands or a serialized CSR actually consume read data.
  for (i <- io.readAddr.indices) {
    val a          = io.readAddr(i)
    val hitQ       = queue(0).valid && queue(0).bits.addr === a
    val hitF0      = io.fwd(0).valid && io.fwd(0).bits.addr === a
    val hitF1      = io.fwd(1).valid && io.fwd(1).bits.addr === a
    val bypassHit  = hitQ || hitF0 || hitF1
    val bypassData = Mux(
      hitF0,
      io.fwd(0).bits.data,
      Mux(hitF1, io.fwd(1).bits.data, queue(0).bits.data),
    )
    val selected = Mux(bypassHit, bypassData, values(i))
    io.readData(i) := Mux(a === 0.U, 0.U, selected)
  }
}
