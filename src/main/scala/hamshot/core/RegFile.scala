package hamshot.core

import chisel3._
import chisel3.util._

class RegWrite extends Bundle {
  val addr = UInt(5.W)
  val data = UInt(32.W)
}

class RegFileIO extends Bundle {
  val readAddr = Vec(2, Input(UInt(5.W)))
  val readData = Vec(2, Output(UInt(32.W)))
  val write    = Input(Valid(new RegWrite))
  val regs     = Output(Vec(32, UInt(32.W)))
}

class RegFile extends Module {
  val io = IO(new RegFileIO)

  val regs = RegInit(VecInit(Seq.fill(32)(0.U(32.W))))

  io.readData(0) := Mux(io.readAddr(0) === 0.U, 0.U, regs(io.readAddr(0)))
  io.readData(1) := Mux(io.readAddr(1) === 0.U, 0.U, regs(io.readAddr(1)))
  io.regs        := regs

  when(io.write.valid && io.write.bits.addr =/= 0.U) {
    regs(io.write.bits.addr) := io.write.bits.data
  }
  regs(0) := 0.U
}
