package hamshot.biu

import chisel3._
import chisel3.util._
import hamshot.AxiBiuParameters
import hamshot.HamshotParameters

class AxiAw extends Bundle {
  val id    = UInt(4.W)
  val addr  = UInt(32.W)
  val len   = UInt(8.W)
  val size  = UInt(3.W)
  val burst = UInt(2.W)
}

class AxiW extends Bundle {
  val data = UInt(32.W)
  val strb = UInt(4.W)
  val last = Bool()
}

class AxiB extends Bundle {
  val id   = UInt(4.W)
  val resp = UInt(2.W)
}

class AxiAr extends Bundle {
  val id    = UInt(4.W)
  val addr  = UInt(32.W)
  val len   = UInt(8.W)
  val size  = UInt(3.W)
  val burst = UInt(2.W)
}

class AxiR extends Bundle {
  val id   = UInt(4.W)
  val data = UInt(32.W)
  val resp = UInt(2.W)
  val last = Bool()
}

class AxiMasterIO extends Bundle {
  val aw = Decoupled(new AxiAw)
  val w  = Decoupled(new AxiW)
  val b  = Flipped(Decoupled(new AxiB))
  val ar = Decoupled(new AxiAr)
  val r  = Flipped(Decoupled(new AxiR))
}

class AxiBiuIO extends BiuBaseIO {
  val axi = new AxiMasterIO
}

/**
  * AXI4 master BIU. Uses 32-bit data beats, INCR bursts and a single
  * outstanding transaction. Read bursts produce one response beat per R beat;
  * write transactions produce one completion response after the B handshake.
  */
class AxiBiu(p: HamshotParameters[AxiBiuParameters])
    extends Biu[AxiBiuParameters](p) {
  type BusIO = AxiBiuIO
  override protected def makeIo(): AxiBiuIO = new AxiBiuIO
  private val aio = io
  override val externalIo: AxiMasterIO = aio.axi

  private val sIdle      = 0.U(3.W)
  private val sAr        = 1.U(3.W)
  private val sR         = 2.U(3.W)
  private val sAw        = 3.U(3.W)
  private val sW         = 4.U(3.W)
  private val sB         = 5.U(3.W)
  private val sAtomicErr = 6.U(3.W)
  private val state      = RegInit(sIdle)

  private val reqAddr = RegInit(0.U(32.W))
  private val reqLen  = RegInit(0.U(4.W))

  busReq.ready := state === sIdle
  when(busReq.fire) {
    reqAddr := busReq.bits.addr
    reqLen  := busReq.bits.len
    state   := Mux(
      busReq.bits.atomic,
      sAtomicErr,
      Mux(busReq.bits.write, sAw, sAr),
    )
  }

  // Read address channel.
  aio.axi.ar.valid      := state === sAr
  aio.axi.ar.bits.id    := 0.U
  aio.axi.ar.bits.addr  := reqAddr
  aio.axi.ar.bits.len   := reqLen
  aio.axi.ar.bits.size  := "b010".U
  aio.axi.ar.bits.burst := "b01".U
  when(aio.axi.ar.fire) {
    state := sR
  }

  // Read data channel. Hold each beat until the client accepts it.
  busResp.valid      := state === sR && aio.axi.r.valid
  busResp.bits.data  := aio.axi.r.bits.data
  busResp.bits.fault := aio.axi.r.bits.resp =/= 0.U
  busResp.bits.last  := aio.axi.r.bits.last
  aio.axi.r.ready    := state === sR && busResp.ready
  when(aio.axi.r.fire && aio.axi.r.bits.last) {
    state := sIdle
  }

  // AXI has no native atomic operation in this master; fail atomics cleanly.
  when(state === sAtomicErr) {
    busResp.valid      := true.B
    busResp.bits.data  := 0.U
    busResp.bits.fault := true.B
    busResp.bits.last  := true.B
    when(busResp.fire) {
      state := sIdle
    }
  }

  // Write address and data channels.
  aio.axi.aw.valid      := state === sAw
  aio.axi.aw.bits.id    := 0.U
  aio.axi.aw.bits.addr  := reqAddr
  aio.axi.aw.bits.len   := reqLen
  aio.axi.aw.bits.size  := "b010".U
  aio.axi.aw.bits.burst := "b01".U
  when(aio.axi.aw.fire) {
    state := sW
  }

  aio.axi.w.valid     := state === sW && busWdata.valid
  aio.axi.w.bits.data := busWdata.bits.data
  aio.axi.w.bits.strb := busWdata.bits.strb
  aio.axi.w.bits.last := busWdata.bits.last
  busWdata.ready      := state === sW && aio.axi.w.ready
  when(aio.axi.w.fire && aio.axi.w.bits.last) {
    state := sB
  }

  // Write response produces the single transaction completion beat.
  busResp.valid      := state === sB && aio.axi.b.valid
  busResp.bits.data  := 0.U
  busResp.bits.fault := aio.axi.b.bits.resp =/= 0.U
  busResp.bits.last  := true.B
  aio.axi.b.ready    := state === sB && busResp.ready
  when(aio.axi.b.fire) {
    state := sIdle
  }
}
