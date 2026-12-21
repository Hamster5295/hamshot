package hamshot.biu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.SimpleBiuParameters

/** External port of the normalized internal Decoupled memory interface. */
class SimpleBiuBusIO extends Bundle {
  val req   = Decoupled(new BiuRequest)
  val wdata = Decoupled(new BiuWriteData)
  val resp  = Flipped(Decoupled(new BiuResponse))
}

class SimpleBiuIO extends BiuBaseIO {
  val bus = new SimpleBiuBusIO
}

/** BIU that directly exposes the internal Decoupled transaction interface. */
class SimpleBiu(p: HamshotParameters[SimpleBiuParameters])
    extends Biu[SimpleBiuParameters](p) {
  type BusIO = SimpleBiuIO
  override protected def makeIo(): SimpleBiuIO = new SimpleBiuIO
  private val sio = io
  override val externalIo: SimpleBiuBusIO = sio.bus

  sio.bus.req.valid := busReq.valid
  sio.bus.req.bits  := busReq.bits
  busReq.ready      := sio.bus.req.ready

  sio.bus.wdata.valid := busWdata.valid
  sio.bus.wdata.bits  := busWdata.bits
  busWdata.ready      := sio.bus.wdata.ready

  busResp.valid      := sio.bus.resp.valid
  busResp.bits       := sio.bus.resp.bits
  sio.bus.resp.ready := busResp.ready
}
