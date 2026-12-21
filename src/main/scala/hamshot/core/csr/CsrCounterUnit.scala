package hamshot.core.csr

import chisel3._
import chisel3.util._

class CsrCounterUnitIO extends Bundle {
  val instRetire  = Input(UInt(2.W))
  val writeAddr   = Input(UInt(12.W))
  val writeData   = Input(UInt(32.W))
  val writeEnable = Input(Bool())

  val mcycle   = Output(UInt(64.W))
  val minstret = Output(UInt(64.W))
  val time     = Output(UInt(64.W))
}

/** Free-running cycle/time counters and retirement counter with CSR writes. */
class CsrCounterUnit extends Module {
  val io = IO(new CsrCounterUnitIO)

  val mcycle   = RegInit(0.U(64.W))
  val minstret = RegInit(0.U(64.W))
  val time     = RegInit(0.U(64.W))

  val nextMcycle     = WireDefault(mcycle + 1.U)
  val minstretPlus1  = minstret + 1.U
  val minstretPlus2  = minstret + 2.U
  val minstretRetire = Mux(
    io.instRetire(1),
    minstretPlus2,
    Mux(io.instRetire(0), minstretPlus1, minstret),
  )
  val nextMinstret = WireDefault(minstretRetire)

  when(io.writeEnable) {
    switch(io.writeAddr) {
      is(CsrAddr.Mcycle) {
        nextMcycle := Cat(mcycle(63, 32), io.writeData)
      }
      is(CsrAddr.Mcycleh) {
        nextMcycle := Cat(io.writeData, mcycle(31, 0))
      }
      is(CsrAddr.Minstret) {
        nextMinstret := Cat(minstret(63, 32), io.writeData)
      }
      is(CsrAddr.Minstreth) {
        nextMinstret := Cat(io.writeData, minstret(31, 0))
      }
    }
  }

  mcycle   := nextMcycle
  minstret := nextMinstret
  time     := time + 1.U

  io.mcycle   := mcycle
  io.minstret := minstret
  io.time     := time
}
