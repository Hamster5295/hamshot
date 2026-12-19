package hamshot.biu

import chisel3._
import chisel3.util._

private class BiuArbiterReq extends Bundle {
  val req = new BiuRequest
  val id  = UInt(3.W)
}

/** Round-robin many-to-one adapter onto a single normalized BIU client. */
class BiuClientArbiter(val clients: Int) extends Module {
  require(clients >= 2 && clients <= 8)
  val io = IO(new Bundle {
    val in  = Vec(clients, Flipped(new BiuClient))
    val out = new BiuClient
  })

  private val idW          = log2Ceil(clients)
  private val arb          = Module(new RRArbiter(new BiuArbiterReq, clients))
  private val active       = RegInit(false.B)
  private val reqSent      = RegInit(false.B)
  private val activeClient = RegInit(0.U(idW.W))
  private val activeReq    = RegInit(0.U.asTypeOf(new BiuRequest))

  for (i <- 0 until clients) {
    arb.io.in(i).valid    := io.in(i).req.valid && !active
    arb.io.in(i).bits.req := io.in(i).req.bits
    arb.io.in(i).bits.id  := i.U
    io.in(i).req.ready    := arb.io.in(i).ready && !active
  }
  arb.io.out.ready := !active

  when(arb.io.out.fire) {
    active       := true.B
    reqSent      := false.B
    activeClient := arb.io.out.bits.id
    activeReq    := arb.io.out.bits.req
  }

  io.out.req.valid := active && !reqSent
  io.out.req.bits  := activeReq
  when(io.out.req.fire) {
    reqSent := true.B
  }

  for (i <- 0 until clients) {
    io.in(i).wdata.ready :=
      active && activeClient === i.U && io.out.wdata.ready
    io.in(i).resp.valid :=
      active && activeClient === i.U && io.out.resp.valid
    io.in(i).resp.bits := io.out.resp.bits
  }
  io.out.wdata.valid := active &&
    io.in(activeClient).wdata.valid
  io.out.wdata.bits := io.in(activeClient).wdata.bits
  io.out.resp.ready := active &&
    io.in(activeClient).resp.ready

  when(io.out.resp.fire && io.out.resp.bits.last) {
    active  := false.B
    reqSent := false.B
  }
}
