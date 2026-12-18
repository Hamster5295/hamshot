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
  val readBank = Input(Vec(readAddr.size, UInt(2.W)))
  val readData = Output(Vec(readAddr.size, UInt(32.W)))
  val write    = Input(Vec(4, Valid(new RegWrite)))
  val fwd      = Input(Vec(2, Valid(new RegWrite)))
  val draining = Output(Bool())

  val bankQuery    = Input(Vec(2 * (if (p.ExtF) 3 else 2), UInt(p.PhysWidth.W)))
  val bankData     = Output(Vec(bankQuery.size, UInt(2.W)))
  val csrQueryAddr = Input(UInt(p.PhysWidth.W))
  val csrBank      = Output(UInt(2.W))
}

/** Four-write-port physical register file. All completions commit in the
  * cycle they arrive, so reads never stall on a pending writeback queue. */
class PhysicalRegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new PhysicalRegFileIO)
  io.draining := false.B

  val values = if (p.Fpga) {
    // Each write port owns a 1W distributed RAM; a two-bit live value table
    // selects the bank holding the latest write for each physical tag. The
    // bank bits are precomputed into the issue token when the producer is
    // issued, keeping the live-table lookup off the operand read path.
    val banks = (0 until 4).map { i =>
      val mem = Mem(p.PhysCount, UInt(32.W))
      when(io.write(i).valid)(mem.write(
        io.write(i).bits.addr,
        io.write(i).bits.data,
      ))
      mem
    }
    val latest = RegInit(VecInit(Seq.fill(p.PhysCount)(0.U(2.W))))
    for (i <- 0 until 4) {
      when(io.write(i).valid) {
        latest(io.write(i).bits.addr) := i.U
      }
    }
    def nextBank(tag: UInt): UInt = {
      val bank = WireDefault(latest(tag))
      for (i <- 0 until 4) {
        when(io.write(i).valid && io.write(i).bits.addr === tag) {
          bank := i.U
        }
      }
      bank
    }
    io.bankData := io.bankQuery.map(nextBank)
    io.csrBank  := latest(io.csrQueryAddr)
    io.readAddr.zip(io.readBank).map { case (a, bank) =>
      val b0 = banks(0).read(a)
      val b1 = banks(1).read(a)
      val b2 = banks(2).read(a)
      val b3 = banks(3).read(a)
      MuxLookup(bank, b0)(
        Seq(0.U -> b0, 1.U -> b1, 2.U -> b2, 3.U -> b3),
      )
    }
  } else {
    io.bankData := VecInit(io.bankQuery.map(_ => 0.U(2.W)))
    io.csrBank  := 0.U
    val mem = Mem(p.PhysCount, UInt(32.W))
    for (i <- 0 until 4) {
      when(io.write(i).valid)(mem.write(
        io.write(i).bits.addr,
        io.write(i).bits.data,
      ))
    }
    io.readAddr.map(a => mem.read(a))
  }

  if (p.Sim) {
    for (w <- io.write) when(w.valid)(assert(w.bits.addr =/= 0.U))
  }

  // Only multiply results can still be pending outside the register file.
  for (i <- io.readAddr.indices) {
    val a          = io.readAddr(i)
    val hitF0      = io.fwd(0).valid && io.fwd(0).bits.addr === a
    val hitF1      = io.fwd(1).valid && io.fwd(1).bits.addr === a
    val bypassHit  = hitF0 || hitF1
    val bypassData = Mux(hitF0, io.fwd(0).bits.data, io.fwd(1).bits.data)
    val selected   = Mux(bypassHit, bypassData, values(i))
    io.readData(i) := Mux(a === 0.U, 0.U, selected)
  }
}
