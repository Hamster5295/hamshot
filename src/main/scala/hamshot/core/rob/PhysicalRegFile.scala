package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RegWrite(implicit p: HamshotParameter) extends Bundle {
  val addr = UInt(p.PhysWidth.W)
  val data = UInt(32.W)
}

class PhysicalRegFileIO(implicit p: HamshotParameter) extends Bundle {
  val readAddr  = Input(Vec(if (p.ExtF) 5 else 4, UInt(p.PhysWidth.W)))
  val readBank  = Input(Vec(readAddr.size, Bool()))
  val readData  = Output(Vec(readAddr.size, UInt(32.W)))
  val write     = Input(Vec(3, Valid(new RegWrite)))
  val fwd       = Input(Vec(3, Valid(new RegWrite)))
  val draining  = Output(Bool())
  val bankQuery =
    Input(Vec(if (p.ExtF) 6 else 4, UInt(p.PhysWidth.W)))
  val bankData     = Output(Vec(bankQuery.size, Bool()))
  val csrQueryAddr = Input(UInt(p.PhysWidth.W))
  val csrBank      = Output(Bool())
}

/** Two single-write banks with a small pending-write queue. Up to two pending
  * writes are committed per cycle; the queue forwards to readers until its
  * entries reach the banks. Queue entries are ordered oldest first and keep
  * write data visible even when more than two producers finish together. */
class PhysicalRegFile(implicit p: HamshotParameter) extends Module {
  val io     = IO(new PhysicalRegFileIO)
  val qDepth = 2
  val queue  = RegInit(
    VecInit(Seq.fill(qDepth)(0.U.asTypeOf(Valid(new RegWrite)))),
  )

  val nCand = qDepth + 3
  val cand  = Wire(Vec(nCand, Valid(new RegWrite)))
  for (i <- 0 until qDepth) cand(i)     := queue(i)
  for (i <- 0 until 3) cand(qDepth + i) := io.write(i)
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
  val prefix    = Wire(Vec(nCand + 1, UInt(4.W)))
  prefix(0) := 0.U
  for (k <- 0 until nCand) {
    prefix(k + 1) := prefix(k) + remaining(k)
  }
  if (p.Sim) assert(prefix(nCand) <= qDepth.U, "writeback queue overflow")
  val next = Wire(Vec(qDepth, Valid(new RegWrite)))
  for (r <- 0 until qDepth) {
    val oh = VecInit((0 until nCand).map(k =>
      remaining(k) && prefix(k) === r.U,
    )).asUInt
    next(r).valid := oh.orR
    next(r).bits  := Mux1H(oh, cand.map(_.bits))
  }
  queue := next

  val ports                         = Seq(port0, port1)
  val latest                        = Reg(UInt(p.PhysCount.W))
  def writeMask(w: Valid[RegWrite]) =
    Mux(w.valid, UIntToOH(w.bits.addr, p.PhysCount), 0.U)
  latest := (latest & ~writeMask(port0)) | writeMask(port1)
  def nextBank(tag: UInt): Bool = {
    val p1 = port1.valid && port1.bits.addr === tag
    val p0 = port0.valid && port0.bits.addr === tag
    Mux(p1, true.B, Mux(p0, false.B, latest(tag)))
  }
  io.bankData := io.bankQuery.map(nextBank)
  // The CSR source is read only after all older instructions retired; pending
  // writes are still covered by the queue bypass, so the registered live table
  // alone selects its bank without feeding writeback back into the read path.
  io.csrBank := latest(io.csrQueryAddr)
  val values = if (p.Fpga) {
    // Each write port owns a 1W distributed RAM; the bank bit is precomputed
    // into the issue token so reads do not look up the live value table.
    val banks = ports.map { w =>
      val mem = Mem(p.PhysCount, UInt(32.W))
      when(w.valid)(mem.write(w.bits.addr, w.bits.data))
      mem
    }
    io.readAddr.zip(io.readBank).map { case (a, b) =>
      Mux(b, banks(1).read(a), banks(0).read(a))
    }
  } else {
    // A single array avoids duplicating storage in standard-cell synthesis.
    val mem = Mem(p.PhysCount, UInt(32.W))
    ports.foreach(w => when(w.valid)(mem.write(w.bits.addr, w.bits.data)))
    io.readAddr.map(a => mem.read(a))
  }
  val bypass = Wire(Vec(qDepth + 3, Valid(new RegWrite)))
  for (i <- 0 until qDepth) bypass(i)     := queue(i)
  for (i <- 0 until 3) bypass(qDepth + i) := io.fwd(i)
  for (i <- io.readAddr.indices) {
    val a   = io.readAddr(i)
    val hit = VecInit((0 until (qDepth + 3)).map(k =>
      bypass(k).valid && bypass(k).bits.addr === a,
    )).asUInt
    io.readData(i) := Mux(
      a === 0.U,
      0.U,
      Mux(hit.orR, Mux1H(hit, bypass.map(_.bits.data)), values(i)),
    )
  }
}
