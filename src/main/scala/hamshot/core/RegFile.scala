package hamshot.core

import chisel3._
import chisel3.util._

class RegWrite extends Bundle {
  val addr = UInt(5.W)
  val data = UInt(32.W)
}

class RegFileIO extends Bundle {
  val readAddr = Vec(4, Input(UInt(5.W)))
  val readData = Vec(4, Output(UInt(32.W)))
  val write    = Vec(2, Input(Valid(new RegWrite)))
  val regs     = Output(Vec(32, UInt(32.W)))
}

/**
  * Dual-commit register file.
  * Reads are combinational. Writes occur on the rising clock edge; when both
  * write ports target the same non-zero register, port 1 (the source of the
  * younger committed instruction) takes priority. x0 is hard-wired to zero.
  */
class RegFile extends Module {
  val io = IO(new RegFileIO)

  val regs = RegInit(VecInit(Seq.fill(32)(0.U(32.W))))

  for (i <- 0 until 4) {
    io.readData(i) := Mux(io.readAddr(i) === 0.U, 0.U, regs(io.readAddr(i)))
  }

  io.regs := regs

  for (i <- 0 until 2) {
    when(io.write(i).valid && io.write(i).bits.addr =/= 0.U) {
      regs(io.write(i).bits.addr) := io.write(i).bits.data
    }
  }
  regs(0) := 0.U
}
