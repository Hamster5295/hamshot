package hamshot.core

import chisel3._
import chisel3.util._

class DualRegFileIO extends Bundle {
  val readAddr = Vec(4, Input(UInt(5.W)))
  val readData = Vec(4, Output(UInt(32.W)))
  val write    = Vec(2, Input(Valid(new RegWrite)))
  val regs     = Output(Vec(32, UInt(32.W)))
}

class DualRegFile extends Module {
  val io = IO(new DualRegFileIO)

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
