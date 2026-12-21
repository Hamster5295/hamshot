package hamshot.core.csr

import chisel3._
import chisel3.util._
import hamshot.isa.Priv

class CsrTrapRouterIO extends Bundle {
  val trap    = Input(Valid(new TrapReq))
  val medeleg = Input(UInt(32.W))
  val mideleg = Input(UInt(32.W))
  val priv    = Input(UInt(2.W))
  val mtvec   = Input(UInt(32.W))
  val stvec   = Input(UInt(32.W))
  val mepc    = Input(UInt(32.W))
  val sepc    = Input(UInt(32.W))

  val trapPc  = Output(UInt(32.W))
  val mretPc  = Output(UInt(32.W))
  val sretPc  = Output(UInt(32.W))
  val trapToS = Output(Bool())
}

/** Trap delegation and trap/return PC selection. */
class CsrTrapRouter extends Module {
  val io = IO(new CsrTrapRouterIO)

  def tvecPc(reg: UInt): UInt = {
    val base = Cat(reg(31, 2), "b00".U(2.W))
    val vec  = base + Cat(io.trap.bits.cause, "b00".U(2.W))
    Mux(io.trap.bits.interrupt && reg(1, 0) === 1.U, vec, base)
  }

  val trapDelegBit = Mux(
    io.trap.bits.interrupt,
    (io.mideleg >> io.trap.bits.cause)(0),
    (io.medeleg >> io.trap.bits.cause)(0),
  )
  val trapToS = io.priv =/= Priv.M && trapDelegBit

  io.trapPc  := Mux(trapToS, tvecPc(io.stvec), tvecPc(io.mtvec))
  io.mretPc  := io.mepc
  io.sretPc  := io.sepc
  io.trapToS := trapToS
}
