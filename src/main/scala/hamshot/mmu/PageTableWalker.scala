package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.SfenceEvent

class PageTableWalkerIO(implicit p: HamshotParameter) extends Bundle {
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
class PageTableWalker(implicit p: HamshotParameter) extends Module {
  val io = IO(new PageTableWalkerIO)

  private val sWalkIdle      = 0.U(3.W)
  private val sWalkReqRoot   = 1.U(3.W)
  private val sWalkWaitRoot  = 2.U(3.W)
  private val sWalkReqLeaf   = 3.U(3.W)
  private val sWalkWaitLeaf  = 4.U(3.W)
  private val sWalkWriteReq  = 5.U(3.W)
  private val sWalkWriteWait = 6.U(3.W)

  private val wState      = RegInit(sWalkIdle)
  private val wOwnerFetch = RegInit(false.B)
  private val wEpoch      = RegInit(0.U(4.W))
  private val wAborted    = RegInit(false.B)
  private val wVa         = RegInit(0.U(32.W))
  private val wPriv       = RegInit(0.U(2.W))
  private val wSum        = RegInit(false.B)
  private val wMxr        = RegInit(false.B)
  private val wIsWrite    = RegInit(false.B)
  private val wIsFetch    = RegInit(false.B)
  private val wAddr       = RegInit(0.U(32.W))
  private val wAsid       = RegInit(0.U(9.W))
  private val wSavedPte   = RegInit(0.U(32.W))
  private val wSavedFlags = RegInit(0.U.asTypeOf(new TlbFlags))
  private val wSavedPhys  = RegInit(0.U(32.W))
  private val wSavedPpn   = RegInit(0.U(20.W))
  private val wSavedSuper = RegInit(false.B)

  io.start.ready := wState === sWalkIdle

  val wIsRootResp = wState === sWalkWaitRoot
  val wIsLeafResp = wState === sWalkWaitLeaf
  val wReadResp   = (wIsRootResp || wIsLeafResp) && io.ptw.resp.valid
  val wWriteResp  = wState === sWalkWriteWait && io.ptw.resp.valid
  val wRespPte    = io.ptw.resp.bits.rdata
  val wPteV       = wRespPte(0)
  val wPteR       = wRespPte(1)
  val wPteW       = wRespPte(2)
  val wPteX       = wRespPte(3)
  val wPteU       = wRespPte(4)
  val wPteG       = wRespPte(5)
  val wPteA       = wRespPte(6)
  val wPteD       = wRespPte(7)
  val wPteLeaf    = wPteR || wPteX
  val wPteBadRW   = !wPteV || (!wPteR && wPteW)
  val wPteInvalid = Mux(
    wIsRootResp,
    wPteBadRW || (wPteLeaf && wRespPte(19, 10) =/= 0.U) ||
      (!wPteLeaf && (wPteD || wPteA || wPteU)),
    wPteBadRW || !wPteLeaf,
  )
  val wPteAccessFault = io.ptw.resp.bits.fault
  val wPteFlags       = Wire(new TlbFlags)
  wPteFlags.r := wPteR
  wPteFlags.w := wPteW
  wPteFlags.x := wPteX
  wPteFlags.u := wPteU
  wPteFlags.g := wPteG
  wPteFlags.d := wPteD
  val wPtePermOk = MmuUtils.checkPermBase(
    wPteFlags,
    wPriv,
    wSum,
    wMxr,
    wIsFetch,
    wIsWrite,
  )
  val wPtePhys = Mux(
    wIsRootResp,
    Cat(wRespPte(29, 20), wVa(21, 0)),
    Cat(wRespPte(29, 10), wVa(11, 0)),
  )
  val wPtePpn20 = Mux(
    wIsRootResp,
    Cat(wRespPte(29, 20), 0.U(10.W)),
    wRespPte(29, 10),
  )
  val wPteNextAddr = Cat(wRespPte(29, 10), wVa(21, 12), 0.U(2.W))
  val wPteUpdated  = wRespPte | "h00000040".U |
    Mux(wIsWrite, "h00000080".U, 0.U)
  val wUpdatedFlags = Wire(new TlbFlags)
  wUpdatedFlags.r := wPteR
  wUpdatedFlags.w := wPteW
  wUpdatedFlags.x := wPteX
  wUpdatedFlags.u := wPteU
  wUpdatedFlags.g := wPteG
  wUpdatedFlags.d := wPteD || wIsWrite

  val wLiveBase  = !wAborted && !io.sfence.valid && !io.walkAbort
  val wLiveData  = wLiveBase && !wOwnerFetch
  val wLiveFetch = wLiveBase && wOwnerFetch
  val wLive      = wLiveData || wLiveFetch
  val wReadLive  = wReadResp && wLive
  val wWriteLive = wWriteResp && wLive

  val wReadFaultAccess =
    wReadLive && wPteAccessFault
  val wReadFaultPage = wReadLive && !wPteAccessFault &&
    (wPteInvalid || (wPteLeaf && !wPtePermOk))
  val wReadNonLeafCont = wReadLive && !wPteAccessFault &&
    !wPteInvalid && !wPteLeaf
  val wReadLeafOk = wReadLive && !wPteAccessFault && !wPteInvalid &&
    wPteLeaf && wPtePermOk
  val wNeedAd          = !wPteA || (wIsWrite && !wPteD)
  val wReadStartWrite  = wReadLeafOk && wNeedAd
  val wReadLeafSuccess = wReadLeafOk && !wNeedAd

  val wWriteFaultAccess = wWriteLive && io.ptw.resp.bits.fault
  val wWriteSuccess     = wWriteLive && !io.ptw.resp.bits.fault

  val wTerminal = wReadFaultAccess || wReadFaultPage ||
    wReadLeafSuccess || wWriteFaultAccess || wWriteSuccess
  val wSuccess   = wReadLeafSuccess || wWriteSuccess
  val wFaultPage = wReadFaultPage
  val wPhys      = Mux(wState === sWalkWriteWait, wSavedPhys, wPtePhys)
  val wFillFlags = Mux(wState === sWalkWriteWait, wSavedFlags, wPteFlags)
  val wFillPpn   = Mux(wState === sWalkWriteWait, wSavedPpn, wPtePpn20)
  val wFillSuper = Mux(wState === sWalkWriteWait, wSavedSuper, wIsRootResp)

  io.ptw.req.valid :=
    (wState === sWalkReqRoot) || (wState === sWalkReqLeaf) ||
      (wState === sWalkWriteReq)
  io.ptw.req.bits.write := wState === sWalkWriteReq
  io.ptw.req.bits.addr  := wAddr
  io.ptw.req.bits.wdata := wSavedPte
  io.ptw.req.bits.wstrb :=
    Mux(wState === sWalkWriteReq, "b1111".U(4.W), 0.U(4.W))
  io.ptw.req.bits.atomic    := false.B
  io.ptw.req.bits.atomicOp  := 0.U
  io.ptw.req.bits.atomicSrc := 0.U
  io.ptw.resp.ready         :=
    wIsRootResp || wIsLeafResp || wState === sWalkWriteWait

  io.result.valid               := wTerminal
  io.result.bits.success        := wSuccess
  io.result.bits.pageFault      := wFaultPage
  io.result.bits.phys           := wPhys
  io.result.bits.fill.va        := wVa
  io.result.bits.fill.ppn       := wFillPpn
  io.result.bits.fill.flags     := wFillFlags
  io.result.bits.fill.asid      := wAsid
  io.result.bits.fill.superpage := wFillSuper
  io.result.bits.isFetch        := wOwnerFetch
  io.result.bits.tag            := wEpoch

  when(wState === sWalkIdle) {
    wAborted := false.B
    when(io.start.fire) {
      wOwnerFetch := io.start.bits.isFetch
      wEpoch      := io.start.bits.tag
      wVa         := io.start.bits.va
      wPriv       := io.start.bits.priv
      wSum        := io.start.bits.sum
      wMxr        := io.start.bits.mxr
      wIsWrite    := io.start.bits.isWrite
      wIsFetch    := io.start.bits.isFetch
      wAsid       := io.start.bits.asid
      wAddr       := Cat(io.start.bits.rootPpn, 0.U(12.W)) +
        Cat(0.U(20.W), io.start.bits.va(31, 22), 0.U(2.W))
      wState := sWalkReqRoot
    }
  }.otherwise {
    when(io.sfence.valid || io.walkAbort || (wOwnerFetch && io.fetchFlush)) {
      wAborted := true.B
    }
  }

  when(wState === sWalkReqRoot && io.ptw.req.ready) {
    wState := sWalkWaitRoot
  }
  when(wState === sWalkReqLeaf && io.ptw.req.ready) {
    wState := sWalkWaitLeaf
  }
  when(wState === sWalkWriteReq && io.ptw.req.ready) {
    wState := sWalkWriteWait
  }
  when(wReadResp) {
    when(wReadNonLeafCont) {
      wAddr  := wPteNextAddr
      wState := sWalkReqLeaf
    }.elsewhen(wReadStartWrite) {
      wSavedPte   := wPteUpdated
      wSavedFlags := wUpdatedFlags
      wSavedPhys  := wPtePhys
      wSavedPpn   := wPtePpn20
      wSavedSuper := wIsRootResp
      wState      := sWalkWriteReq
    }.otherwise {
      wState := sWalkIdle
    }
  }
  when(wWriteResp) {
    wState := sWalkIdle
  }
}
