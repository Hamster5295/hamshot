package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.DataReq
import hamshot.DataResp
import hamshot.FetchPort
import hamshot.FetchReq
import hamshot.FetchResp
import hamshot.HamshotParameter
import hamshot.biu.BiuClient
import hamshot.biu.BiuWriteData

class UncachedFetchIO(implicit p: HamshotParameter) extends Bundle {
  val req      = Flipped(Decoupled(new FetchReq))
  val reqFault = Input(Bool())
  val resp     = Decoupled(new FetchResp)
  val biu      = new BiuClient
  val busy     = Output(Bool())
}

/** Serialized uncached/PMA-fault instruction fetch path. */
class UncachedFetch(implicit p: HamshotParameter) extends Module {
  val io = IO(new UncachedFetchIO)

  private val sIdle     = 0.U(2.W)
  private val sReq      = 1.U(2.W)
  private val sWait     = 2.U(2.W)
  private val sResp     = 3.U(2.W)
  private val state     = RegInit(sIdle)
  private val beat      = RegInit(false.B)
  private val low       = RegInit(0.U(32.W))
  private val fault     = RegInit(false.B)
  private val respData  = RegInit(0.U(64.W))
  private val respFault = RegInit(false.B)
  private val addrReg   = RegInit(0.U(32.W))

  io.req.ready := state === sIdle
  io.busy      := state =/= sIdle

  io.biu.req.valid          := state === sReq
  io.biu.req.bits.write     := false.B
  io.biu.req.bits.addr      := addrReg
  io.biu.req.bits.len       := 1.U
  io.biu.req.bits.atomic    := false.B
  io.biu.req.bits.atomicOp  := 0.U
  io.biu.req.bits.atomicSrc := 0.U
  io.biu.wdata.valid        := false.B
  io.biu.wdata.bits         := 0.U.asTypeOf(new BiuWriteData)
  io.biu.resp.ready         := state === sWait

  io.resp.valid          := state === sResp
  io.resp.bits.inst      := respData
  io.resp.bits.fault     := respFault
  io.resp.bits.pageFault := false.B

  when(io.req.fire) {
    when(io.reqFault) {
      respData  := 0.U
      respFault := true.B
      state     := sResp
    }.otherwise {
      addrReg := io.req.bits.addr
      state   := sReq
    }
  }

  when(state === sReq && io.biu.req.fire) {
    state := sWait
    beat  := false.B
    fault := false.B
  }

  when(state === sWait && io.biu.resp.fire) {
    when(!beat) {
      low  := io.biu.resp.bits.data
      beat := true.B
    }.otherwise {
      respData  := Cat(io.biu.resp.bits.data, low)
      respFault := fault || io.biu.resp.bits.fault
      state     := sResp
    }
    when(!beat) {
      fault := fault || io.biu.resp.bits.fault
    }
  }

  when(state === sResp && io.resp.fire) {
    state := sIdle
  }
}

class UncachedDataIO(implicit p: HamshotParameter) extends Bundle {
  val req      = Flipped(Decoupled(new DataReq))
  val reqFault = Input(Bool())
  val resp     = Decoupled(new DataResp)
  val biu      = new BiuClient
  val busy     = Output(Bool())
}

/** Serialized uncached/PMA-fault data access path. */
class UncachedData(implicit p: HamshotParameter) extends Module {
  val io = IO(new UncachedDataIO)

  private val tIdle = 0.U(3.W)
  private val tReq  = 1.U(3.W)
  private val tData = 2.U(3.W)
  private val tWait = 3.U(3.W)
  private val tResp = 4.U(3.W)
  private val state = RegInit(tIdle)

  private val reqReg    = RegInit(0.U.asTypeOf(new DataReq))
  private val respData  = RegInit(0.U(32.W))
  private val respFault = RegInit(false.B)

  io.req.ready := state === tIdle
  io.busy      := state =/= tIdle

  io.biu.req.valid          := state === tReq
  io.biu.req.bits.write     := reqReg.write && !reqReg.atomic
  io.biu.req.bits.addr      := reqReg.addr
  io.biu.req.bits.len       := 0.U
  io.biu.req.bits.atomic    := reqReg.atomic
  io.biu.req.bits.atomicOp  := reqReg.atomicOp
  io.biu.req.bits.atomicSrc := reqReg.atomicSrc
  io.biu.wdata.valid        := state === tData && !reqReg.atomic
  io.biu.wdata.bits.data    := reqReg.wdata
  io.biu.wdata.bits.strb    := reqReg.wstrb
  io.biu.wdata.bits.last    := true.B
  io.biu.resp.ready         := state === tWait

  io.resp.valid          := state === tResp
  io.resp.bits.rdata     := respData
  io.resp.bits.fault     := respFault
  io.resp.bits.pageFault := false.B

  when(io.req.fire) {
    reqReg := io.req.bits
    when(io.reqFault) {
      respData  := 0.U
      respFault := true.B
      state     := tResp
    }.otherwise {
      state := tReq
    }
  }

  when(state === tReq && io.biu.req.fire) {
    state := Mux(reqReg.write && !reqReg.atomic, tData, tWait)
  }

  when(state === tData && io.biu.wdata.fire) {
    state := tWait
  }

  when(state === tWait && io.biu.resp.fire) {
    respData := Mux(
      reqReg.atomic,
      io.biu.resp.bits.data,
      Mux(reqReg.write, 0.U, io.biu.resp.bits.data),
    )
    respFault := io.biu.resp.bits.fault
    state     := tResp
  }

  when(state === tResp && io.resp.fire) {
    state := tIdle
  }
}
