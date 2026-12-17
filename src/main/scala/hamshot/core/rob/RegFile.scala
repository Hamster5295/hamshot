package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RegWrite(implicit p: HamshotParameter) extends Bundle {
  val addr = UInt(p.XRegAddrWidth.W)
  val data = UInt(p.XLEN.W)
}

class RegFileIO(implicit p: HamshotParameter) extends Bundle {
  val readAddr     = Vec(4, Input(UInt(p.XRegAddrWidth.W)))
  val readData     = Vec(4, Output(UInt(p.XLEN.W)))
  val readHold     = Input(Bool())
  val archReadAddr = Input(UInt(p.XRegAddrWidth.W))
  val archReadData = Output(UInt(p.XLEN.W))
  val write        = Vec(2, Input(Valid(new RegWrite)))
  val regs         = Output(Vec(1 << p.XRegAddrWidth, UInt(p.XLEN.W)))
}

/**
  * Dual-write register file using a live-value table over two single-write
  * distributed-RAM banks.
  *
  * Reads are asynchronous with the addresses registered internally, matching
  * the one-cycle read timing expected by the frontend. Port 0 writes bank 0
  * and port 1 writes bank 1; a per-register live-value bit selects the most
  * recent bank on each read. Writes occur on the rising clock edge and port 1
  * wins when both ports target the same non-zero register. `written` provides
  * the reset value of zero without resetting the RAM arrays. x0 is hard-wired
  * to zero.
  *
  * `regs` is the architectural view used by simulation and debug.
  */
class RegFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new RegFileIO)

  val regCount  = 1 << p.XRegAddrWidth
  val bank0     = Mem(regCount, UInt(p.XLEN.W))
  val bank1     = Mem(regCount, UInt(p.XLEN.W))
  val written   = RegInit(VecInit(Seq.fill(regCount)(false.B)))
  val latest1   = RegInit(VecInit(Seq.fill(regCount)(false.B)))
  val readAddrQ =
    RegInit(VecInit(Seq.fill(4)(0.U(p.XRegAddrWidth.W))))

  when(!io.readHold) {
    readAddrQ := io.readAddr
  }

  def readValue(addr: UInt): UInt = {
    val d0 = bank0.read(addr)
    val d1 = bank1.read(addr)
    Mux(
      addr === 0.U,
      0.U,
      Mux(
        !written(addr),
        0.U,
        Mux(latest1(addr), d1, d0),
      ),
    )
  }

  for (i <- 0 until 4) {
    io.readData(i) := readValue(readAddrQ(i))
  }
  io.archReadData := readValue(io.archReadAddr)

  when(io.write(0).valid && io.write(0).bits.addr =/= 0.U) {
    bank0.write(io.write(0).bits.addr, io.write(0).bits.data)
  }
  when(io.write(1).valid && io.write(1).bits.addr =/= 0.U) {
    bank1.write(io.write(1).bits.addr, io.write(1).bits.data)
  }
  for (r <- 0 until regCount) {
    val addr = r.U(p.XRegAddrWidth.W)
    when(io.write(0).valid && io.write(0).bits.addr === addr &&
      addr =/= 0.U) {
      written(r) := true.B
      latest1(r) := false.B
    }
    when(io.write(1).valid && io.write(1).bits.addr === addr &&
      addr =/= 0.U) {
      written(r) := true.B
      latest1(r) := true.B
    }
  }

  if (p.Sim) {
    val simRegs = RegInit(
      VecInit(Seq.fill(regCount)(0.U(p.XLEN.W))),
    )
    for (i <- 0 until 2) {
      when(io.write(i).valid && io.write(i).bits.addr =/= 0.U) {
        simRegs(io.write(i).bits.addr) := io.write(i).bits.data
      }
    }
    simRegs(0) := 0.U
    io.regs    := simRegs
  } else {
    io.regs := 0.U.asTypeOf(Vec(regCount, UInt(p.XLEN.W)))
  }
}
