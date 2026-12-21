package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.core.SfenceEvent

class PageTableWalkerIO(implicit p: HamshotParameters[_]) extends Bundle {
  val start = Flipped(Decoupled(new PtwRequest))
  val ptw   = new DataPort

  val sfence     = Input(Valid(new SfenceEvent))
  val walkAbort  = Input(Bool())
  val fetchFlush = Input(Bool())

  val result = Output(Valid(new PtwResult))
}

/**
  * Shared Sv32 page-table walker.
  *
  * Requests are accepted when idle. A walk performs up to two PTE reads,
  * updates A/D bits through a PTE write when required, and produces the final
  * translation or fault combinationally on the response cycle. Abort inputs
  * suppress live results and fills while allowing the outstanding PTW response
  * to drain.
  */
class PageTableWalker(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new PageTableWalkerIO)

  // FSM & Request State

  private val sIdle      = 0.U(3.W)
  private val sReqRoot   = 1.U(3.W)
  private val sWaitRoot  = 2.U(3.W)
  private val sReqLeaf   = 3.U(3.W)
  private val sWaitLeaf  = 4.U(3.W)
  private val sWriteReq  = 5.U(3.W)
  private val sWriteWait = 6.U(3.W)

  private val state      = RegInit(sIdle)
  private val ownerFetch = RegInit(false.B)
  private val epoch      = RegInit(0.U(4.W))
  private val aborted    = RegInit(false.B)
  private val va         = RegInit(0.U(32.W))
  private val priv       = RegInit(0.U(2.W))
  private val sum        = RegInit(false.B)
  private val mxr        = RegInit(false.B)
  private val isWrite    = RegInit(false.B)
  private val isFetch    = RegInit(false.B)
  private val addr       = RegInit(0.U(32.W))
  private val asid       = RegInit(0.U(9.W))
  private val savedPte   = RegInit(0.U(32.W))
  private val savedFlags = RegInit(0.U.asTypeOf(new TlbFlags))
  private val savedPhys  = RegInit(0.U(32.W))
  private val savedPpn   = RegInit(0.U(20.W))
  private val savedSuper = RegInit(false.B)

  io.start.ready := state === sIdle

  // Response & PTE Decode

  val isRootResp = state === sWaitRoot
  val isLeafResp = state === sWaitLeaf
  val readResp   = (isRootResp || isLeafResp) && io.ptw.resp.valid
  val writeResp  = state === sWriteWait && io.ptw.resp.valid
  val respPte    = io.ptw.resp.bits.rdata
  val pteV       = respPte(0)
  val pteR       = respPte(1)
  val pteW       = respPte(2)
  val pteX       = respPte(3)
  val pteU       = respPte(4)
  val pteG       = respPte(5)
  val pteA       = respPte(6)
  val pteD       = respPte(7)
  val pteLeaf    = pteR || pteX
  val pteBadRW   = !pteV || (!pteR && pteW)
  val pteInvalid = Mux(
    isRootResp,
    pteBadRW || (pteLeaf && respPte(19, 10) =/= 0.U) ||
      (!pteLeaf && (pteD || pteA || pteU)),
    pteBadRW || !pteLeaf,
  )
  val pteAccessFault = io.ptw.resp.bits.fault
  val pteFlags       = Wire(new TlbFlags)
  pteFlags.r := pteR
  pteFlags.w := pteW
  pteFlags.x := pteX
  pteFlags.u := pteU
  pteFlags.g := pteG
  pteFlags.d := pteD
  val ptePermOk = MmuUtils.checkPermBase(
    pteFlags,
    priv,
    sum,
    mxr,
    isFetch,
    isWrite,
  )
  val ptePhys = Mux(
    isRootResp,
    Cat(respPte(29, 20), va(21, 0)),
    Cat(respPte(29, 10), va(11, 0)),
  )
  val ptePpn20 = Mux(
    isRootResp,
    Cat(respPte(29, 20), 0.U(10.W)),
    respPte(29, 10),
  )
  val pteNextAddr = Cat(respPte(29, 10), va(21, 12), 0.U(2.W))
  val pteUpdated  = respPte | "h00000040".U |
    Mux(isWrite, "h00000080".U, 0.U)
  val updatedFlags = Wire(new TlbFlags)
  updatedFlags.r := pteR
  updatedFlags.w := pteW
  updatedFlags.x := pteX
  updatedFlags.u := pteU
  updatedFlags.g := pteG
  updatedFlags.d := pteD || isWrite

  // Access & Fault Classification

  val liveBase  = !aborted && !io.sfence.valid && !io.walkAbort
  val liveData  = liveBase && !ownerFetch
  val liveFetch = liveBase && ownerFetch
  val live      = liveData || liveFetch
  val readLive  = readResp && live
  val writeLive = writeResp && live

  val readFaultAccess =
    readLive && pteAccessFault
  val readFaultPage = readLive && !pteAccessFault &&
    (pteInvalid || (pteLeaf && !ptePermOk))
  val readNonLeafCont = readLive && !pteAccessFault &&
    !pteInvalid && !pteLeaf
  val readLeafOk = readLive && !pteAccessFault && !pteInvalid &&
    pteLeaf && ptePermOk
  val needAd          = !pteA || (isWrite && !pteD)
  val readStartWrite  = readLeafOk && needAd
  val readLeafSuccess = readLeafOk && !needAd

  val writeFaultAccess = writeLive && io.ptw.resp.bits.fault
  val writeSuccess     = writeLive && !io.ptw.resp.bits.fault

  val terminal = readFaultAccess || readFaultPage ||
    readLeafSuccess || writeFaultAccess || writeSuccess
  val success   = readLeafSuccess || writeSuccess
  val faultPage = readFaultPage
  val phys      = Mux(state === sWriteWait, savedPhys, ptePhys)
  val fillFlags = Mux(state === sWriteWait, savedFlags, pteFlags)
  val fillPpn   = Mux(state === sWriteWait, savedPpn, ptePpn20)
  val fillSuper = Mux(state === sWriteWait, savedSuper, isRootResp)

  // BIU & Result Wiring

  io.ptw.req.valid :=
    (state === sReqRoot) || (state === sReqLeaf) ||
      (state === sWriteReq)
  io.ptw.req.bits.write := state === sWriteReq
  io.ptw.req.bits.addr  := addr
  io.ptw.req.bits.wdata := savedPte
  io.ptw.req.bits.wstrb :=
    Mux(state === sWriteReq, "b1111".U(4.W), 0.U(4.W))
  io.ptw.req.bits.atomic    := false.B
  io.ptw.req.bits.atomicOp  := 0.U
  io.ptw.req.bits.atomicSrc := 0.U
  io.ptw.resp.ready         :=
    isRootResp || isLeafResp || state === sWriteWait

  io.result.valid               := terminal
  io.result.bits.success        := success
  io.result.bits.pageFault      := faultPage
  io.result.bits.phys           := phys
  io.result.bits.fill.va        := va
  io.result.bits.fill.ppn       := fillPpn
  io.result.bits.fill.flags     := fillFlags
  io.result.bits.fill.asid      := asid
  io.result.bits.fill.superpage := fillSuper
  io.result.bits.isFetch        := ownerFetch
  io.result.bits.tag            := epoch

  // Start & Abort

  when(state === sIdle) {
    aborted := false.B
    when(io.start.fire) {
      ownerFetch := io.start.bits.isFetch
      epoch      := io.start.bits.tag
      va         := io.start.bits.va
      priv       := io.start.bits.priv
      sum        := io.start.bits.sum
      mxr        := io.start.bits.mxr
      isWrite    := io.start.bits.isWrite
      isFetch    := io.start.bits.isFetch
      asid       := io.start.bits.asid
      addr       := Cat(io.start.bits.rootPpn, 0.U(12.W)) +
        Cat(0.U(20.W), io.start.bits.va(31, 22), 0.U(2.W))
      state := sReqRoot
    }
  }.otherwise {
    when(io.sfence.valid || io.walkAbort || (ownerFetch && io.fetchFlush)) {
      aborted := true.B
    }
  }

  // FSM Transitions

  when(state === sReqRoot && io.ptw.req.ready) {
    state := sWaitRoot
  }
  when(state === sReqLeaf && io.ptw.req.ready) {
    state := sWaitLeaf
  }
  when(state === sWriteReq && io.ptw.req.ready) {
    state := sWriteWait
  }
  when(readResp) {
    when(readNonLeafCont) {
      addr  := pteNextAddr
      state := sReqLeaf
    }.elsewhen(readStartWrite) {
      savedPte   := pteUpdated
      savedFlags := updatedFlags
      savedPhys  := ptePhys
      savedPpn   := ptePpn20
      savedSuper := isRootResp
      state      := sWriteReq
    }.otherwise {
      state := sIdle
    }
  }
  when(writeResp) {
    state := sIdle
  }
}
