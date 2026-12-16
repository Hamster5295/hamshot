package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RegWrite(implicit p: HamshotParameter) extends Bundle {
  val addr = UInt(p.XRegAddrWidth.W)
  val data = UInt(p.XLEN.W)
}

class RegFileIO(implicit p: HamshotParameter) extends Bundle {
  val readAddr = Vec(4, Input(UInt(p.XRegAddrWidth.W)))
  val readData = Vec(4, Output(UInt(p.XLEN.W)))
  val write    = Vec(2, Input(Valid(new RegWrite)))
  val regs     = Output(Vec(1 << p.XRegAddrWidth, UInt(p.XLEN.W)))
}

/**
  * Dual-commit register file implemented with synchronous-read memory.
  *
  * Reads have one-cycle latency: `readData(i)` in cycle N reflects `readAddr(i)`
  * sampled on the preceding rising edge. A reset-cleared written-address vector
  * supplies the architectural reset value of zero without resetting every RAM
  * entry, and a write-bypass register keeps simultaneous reads and commits
  * coherent when they target the same register. When both write ports target
  * the same non-zero register, port 1 (the younger committed instruction) takes
  * priority. x0 is hard-wired to zero.
  *
  * `regs` is a simulation-only architectural view backed by a shadow register
  * array when `p.Sim` is true; it is tied to zero for synthesis.
  */
class RegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new RegFileIO)

  val mem       = SyncReadMem(1 << p.XRegAddrWidth, UInt(p.XLEN.W))
  val written   = RegInit(VecInit(Seq.fill(1 << p.XRegAddrWidth)(false.B)))
  val readAddrQ = RegInit(0.U.asTypeOf(io.readAddr))
  val writeQ    = RegInit(0.U.asTypeOf(io.write))

  val rawRead = Wire(Vec(4, UInt(p.XLEN.W)))
  for (i <- 0 until 4) {
    rawRead(i) := mem.read(io.readAddr(i))
  }

  readAddrQ := io.readAddr
  writeQ    := io.write

  for (i <- 0 until 4) {
    val addr    = readAddrQ(i)
    val bypass1 = writeQ(1).valid && writeQ(1).bits.addr =/= 0.U &&
      writeQ(1).bits.addr === addr
    val bypass0 = writeQ(0).valid && writeQ(0).bits.addr =/= 0.U &&
      writeQ(0).bits.addr === addr
    io.readData(i) := Mux(
      addr === 0.U,
      0.U,
      Mux(
        bypass1,
        writeQ(1).bits.data,
        Mux(
          bypass0,
          writeQ(0).bits.data,
          Mux(written(addr), rawRead(i), 0.U),
        ),
      ),
    )
  }

  if (p.Sim) {
    val simRegs = RegInit(
      VecInit(Seq.fill(1 << p.XRegAddrWidth)(0.U(p.XLEN.W))),
    )
    for (i <- 0 until 2) {
      when(io.write(i).valid && io.write(i).bits.addr =/= 0.U) {
        simRegs(io.write(i).bits.addr) := io.write(i).bits.data
      }
    }
    simRegs(0) := 0.U
    io.regs    := simRegs
  } else {
    io.regs := 0.U.asTypeOf(Vec(1 << p.XRegAddrWidth, UInt(p.XLEN.W)))
  }

  val w0Valid = io.write(0).valid && io.write(0).bits.addr =/= 0.U &&
    !(io.write(1).valid && io.write(1).bits.addr =/= 0.U &&
      io.write(1).bits.addr === io.write(0).bits.addr)
  val w1Valid = io.write(1).valid && io.write(1).bits.addr =/= 0.U

  when(w0Valid) {
    mem.write(io.write(0).bits.addr, io.write(0).bits.data)
    written(io.write(0).bits.addr) := true.B
  }
  when(w1Valid) {
    mem.write(io.write(1).bits.addr, io.write(1).bits.data)
    written(io.write(1).bits.addr) := true.B
  }
}
