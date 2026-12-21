package hamshot.biu

import chisel3._
import chisel3.util._
import hamshot.BiuParameters
import hamshot.HamshotParameters

/**
  * One normalized BIU transaction.
  *
  * The address is word aligned and `len` is the number of beats minus one.
  * Reads return `len + 1` response beats. Writes consume `len + 1` write-data
  * beats and return a single completion response beat with `last` set.
  */
class BiuRequest extends Bundle {
  val write     = Bool()
  val addr      = UInt(32.W)
  val len       = UInt(4.W)
  val atomic    = Bool()
  val atomicOp  = UInt(4.W)
  val atomicSrc = UInt(32.W)
}

class BiuWriteData extends Bundle {
  val data = UInt(32.W)
  val strb = UInt(4.W)
  val last = Bool()
}

class BiuResponse extends Bundle {
  val data  = UInt(32.W)
  val fault = Bool()
  val last  = Bool()
}

/**
  * Client-side memory port used by caches and uncached paths.
  * `req` and `wdata` are driven by the client; `resp` is returned by the BIU.
  */
class BiuClient extends Bundle {
  val req   = Decoupled(new BiuRequest)
  val wdata = Decoupled(new BiuWriteData)
  val resp  = Flipped(Decoupled(new BiuResponse))
}

/** Fixed core/cache-facing BIU IO. Subclasses add their own external bus ports. */
class BiuBaseIO extends Bundle {
  val clients = Vec(
    Biu.ClientCount,
    Flipped(new BiuClient),
  )
}

object Biu {
  val IcacheClient:    Int = 0
  val DcacheClient:    Int = 1
  val IUncachedClient: Int = 2
  val DUncachedClient: Int = 3
  val PtwClient:       Int = 4
  val ClientCount:     Int = 5
}

private class BiuArbRequest extends Bundle {
  val req = new BiuRequest
  val id  = UInt(log2Ceil(Biu.ClientCount).W)
}

/**
  * Bus interface unit base.
  *
  * Collects cache and uncached memory requests, arbitrates one transaction at
  * a time, and forwards a normalized burst stream between the selected client
  * and the concrete bus implementation. This class deliberately does not
  * define any external bus IO; SimpleBiu and AxiBiu extend it and add their
  * own bus-facing ports.
  */
abstract class Biu[P <: BiuParameters](
    val p: HamshotParameters[P],
) extends Module {
  type BusIO <: BiuBaseIO
  type ExternalIO = P#ExternalIO
  protected def makeIo(): BusIO
  val io:                 BusIO = IO(makeIo())
  def externalIo:         ExternalIO

  private val reqArb = Module(
    new RRArbiter(new BiuArbRequest, Biu.ClientCount),
  )
  private val active       = RegInit(false.B)
  private val reqSent      = RegInit(false.B)
  private val activeClient =
    RegInit(0.U(log2Ceil(Biu.ClientCount).W))
  private val activeReq = RegInit(0.U.asTypeOf(new BiuRequest))

  for (i <- 0 until Biu.ClientCount) {
    reqArb.io.in(i).valid    := io.clients(i).req.valid && !active
    reqArb.io.in(i).bits.req := io.clients(i).req.bits
    reqArb.io.in(i).bits.id  := i.U
    io.clients(i).req.ready  := reqArb.io.in(i).ready && !active
  }
  reqArb.io.out.ready := !active

  when(reqArb.io.out.fire) {
    active       := true.B
    reqSent      := false.B
    activeClient := reqArb.io.out.bits.id
    activeReq    := reqArb.io.out.bits.req
  }

  /** Normalized stream between the common front end and subclass bus logic. */
  protected val busReq   = Wire(Decoupled(new BiuRequest))
  protected val busWdata = Wire(Decoupled(new BiuWriteData))
  protected val busResp  = Wire(Decoupled(new BiuResponse))

  busReq.valid := active && !reqSent
  busReq.bits  := activeReq
  when(busReq.fire) {
    reqSent := true.B
  }

  val cacheEnabled = p.L1Cache.I.Enabled || p.L1Cache.D.Enabled
  if (cacheEnabled) {
    // Per-client response registers decouple the external bus response path
    // from client/cache timing. One response beat per cycle is still kept.
    val respValid =
      RegInit(VecInit(Seq.fill(Biu.ClientCount)(false.B)))
    val respData = RegInit(
      VecInit(Seq.fill(Biu.ClientCount)(0.U.asTypeOf(new BiuResponse))),
    )

    for (i <- 0 until Biu.ClientCount) {
      io.clients(i).wdata.ready :=
        active && activeClient === i.U && busWdata.ready
      io.clients(i).resp.valid := respValid(i)
      io.clients(i).resp.bits  := respData(i)
      val take = active && activeClient === i.U && busResp.valid &&
        (!respValid(i) || io.clients(i).resp.ready)
      when(take) {
        respValid(i) := true.B
        respData(i)  := busResp.bits
      }.elsewhen(respValid(i) && io.clients(i).resp.ready) {
        respValid(i) := false.B
      }
    }
    busWdata.valid := active && io.clients(activeClient).wdata.valid
    busWdata.bits  := io.clients(activeClient).wdata.bits
    busResp.ready  := active &&
      (!respValid(activeClient) || io.clients(activeClient).resp.ready)
  } else {
    // Cacheless builds preserve the original direct response routing.
    for (i <- 0 until Biu.ClientCount) {
      io.clients(i).wdata.ready :=
        active && activeClient === i.U && busWdata.ready
      io.clients(i).resp.valid :=
        active && activeClient === i.U && busResp.valid
      io.clients(i).resp.bits := busResp.bits
    }
    busWdata.valid := active && io.clients(activeClient).wdata.valid
    busWdata.bits  := io.clients(activeClient).wdata.bits
    busResp.ready  := active && io.clients(activeClient).resp.ready
  }

  when(busResp.fire && busResp.bits.last) {
    active  := false.B
    reqSent := false.B
  }
}
