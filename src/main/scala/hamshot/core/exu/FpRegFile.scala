package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.rob.RegWrite

class FpRegFileIO(implicit p: HamshotParameter) extends Bundle {
  val readAddr = Vec(6, Input(UInt(5.W)))
  val readData = Vec(6, Output(UInt(p.XLEN.W)))
  val write    = Vec(2, Input(Valid(new RegWrite)))
  val regs     = Output(Vec(32, UInt(p.XLEN.W)))
}

/**
  * Dual-commit floating-point register file.
  * Reads are combinational. Writes occur on the rising clock edge; port 1 has
  * priority when both write ports target the same register. f0 is writable.
  */
class FpRegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new FpRegFileIO)

  val regs = RegInit(VecInit(Seq.fill(32)(0.U(p.XLEN.W))))

  for (i <- 0 until 6) {
    io.readData(i) := regs(io.readAddr(i))
  }

  io.regs := regs

  for (i <- 0 until 2) {
    when(io.write(i).valid) {
      regs(io.write(i).bits.addr) := io.write(i).bits.data
    }
  }
}
