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
}

/** Standard-cell targets use one three-write array. FPGA targets use three
  * single-write distributed RAM banks selected by a two-bit live-value table.
  * Simultaneous writes always target distinct physical registers.
  */
class PhysicalRegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new PhysicalRegFileIO)

  val ports = io.write.toSeq
  if (p.Sim) {
    for (w <- io.write) when(w.valid)(assert(w.bits.addr =/= 0.U))
    when(ports(0).valid && ports(1).valid)(assert(ports(0).bits.addr =/=
      ports(1).bits.addr))
    when(ports(0).valid && ports(2).valid)(assert(ports(0).bits.addr =/=
      ports(2).bits.addr))
    when(ports(1).valid && ports(2).valid)(assert(ports(1).bits.addr =/=
      ports(2).bits.addr))
  }

  val values = if (p.Fpga) {
    val banks = ports.map { w =>
      val mem = Mem(p.PhysCount, UInt(32.W))
      when(w.valid)(mem.write(w.bits.addr, w.bits.data))
      mem
    }
    val latest = RegInit(VecInit(Seq.fill(p.PhysCount)(0.U(2.W))))
    for (i <- 0 until p.PhysCount) {
      val a = i.U(p.PhysWidth.W)
      for ((w, pidx) <- ports.zipWithIndex) {
        when(w.valid && w.bits.addr === a)(latest(i) := pidx.U)
      }
    }
    io.readAddr.map { a =>
      val sel = latest(a)
      Mux(
        sel === 0.U,
        banks(0).read(a),
        Mux(sel === 1.U, banks(1).read(a), banks(2).read(a)),
      )
    }
  } else {
    val mem = Mem(p.PhysCount, UInt(32.W))
    ports.foreach(w => when(w.valid)(mem.write(w.bits.addr, w.bits.data)))
    io.readAddr.map(a => mem.read(a))
  }
  for (i <- io.readAddr.indices) {
    val a = io.readAddr(i)
    io.readData(i) := Mux(a === 0.U, 0.U, values(i))
  }
}
