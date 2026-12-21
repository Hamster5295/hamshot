package hamshot.cache

import chisel3._
import chisel3.util._

class L2SnoopUnitIO extends Bundle {
  val load       = Input(Bool())
  val loadMask   = Input(UInt(4.W))
  val active     = Input(Bool())
  val evict      = Input(Bool())
  val lineAddr   = Input(UInt(32.W))
  val victimLine = Input(UInt(32.W))

  val pending = Output(Bool())
  val snoop   = Vec(4, Decoupled(new CacheSnoopReq))
}

/** L2 snoop mask tracking and invalidation request driver. */
class L2SnoopUnit extends Module {
  val io = IO(new L2SnoopUnitIO)

  private val snoopMask = RegInit(0.U(4.W))
  private val snIdx     = PriorityEncoder(snoopMask)

  for (i <- 0 until 4) {
    io.snoop(i).valid     := false.B
    io.snoop(i).bits.addr := 0.U
  }
  io.pending := snoopMask.orR

  when(io.load) {
    snoopMask := io.loadMask
  }
  when(io.active && snoopMask.orR) {
    io.snoop(snIdx).valid     := true.B
    io.snoop(snIdx).bits.addr := Mux(io.evict, io.victimLine, io.lineAddr)
    when(io.snoop(snIdx).fire) {
      snoopMask := snoopMask & ~(1.U(4.W) << snIdx)
    }
  }
}
