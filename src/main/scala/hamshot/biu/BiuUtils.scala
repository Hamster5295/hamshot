package hamshot.biu

import chisel3._
import chisel3.util._

/** Reusable wiring helpers for normalized BIU clients. */
object BiuUtils {

  /** Drive an unused or inactive client as an always-ready empty endpoint. */
  def tieIdle(client: BiuClient): Unit = {
    client.req.valid   := false.B
    client.req.bits    := 0.U.asTypeOf(new BiuRequest)
    client.wdata.valid := false.B
    client.wdata.bits  := 0.U.asTypeOf(new BiuWriteData)
    client.resp.ready  := false.B
  }

  /** Connect two BIU clients with facing directions. */
  def attach(dst: BiuClient, src: BiuClient): Unit = {
    dst.req.valid := src.req.valid
    dst.req.bits  := src.req.bits
    src.req.ready := dst.req.ready

    dst.wdata.valid := src.wdata.valid
    dst.wdata.bits  := src.wdata.bits
    src.wdata.ready := dst.wdata.ready

    src.resp.valid := dst.resp.valid
    src.resp.bits  := dst.resp.bits
    dst.resp.ready := src.resp.ready
  }
}
