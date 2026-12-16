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
  * Dual-commit register file.
  * Reads are combinational. Writes occur on the rising clock edge; when both
  * write ports target the same non-zero register, port 1 (the source of the
  * younger committed instruction) takes priority. x0 is hard-wired to zero.
  */
class RegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new RegFileIO)

  val regs = RegInit(VecInit(Seq.fill(1 << p.XRegAddrWidth)(0.U(p.XLEN.W))))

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
