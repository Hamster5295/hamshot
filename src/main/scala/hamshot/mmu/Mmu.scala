package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.DataReq
import hamshot.DataResp
import hamshot.FetchPort
import hamshot.FetchReq
import hamshot.FetchResp
import hamshot.HamshotParameter
import hamshot.core.MmuCsrContext
import hamshot.core.SfenceEvent
import hamshot.isa.AtomicOp
import hamshot.isa.Priv

/** Cached leaf permission bits stored in the unified TLB. */
class TlbFlags extends Bundle {
  val r = Bool()
  val w = Bool()
  val x = Bool()
  val u = Bool()
  val g = Bool()
  val d = Bool()
}

class TlbLookup extends Bundle {
  val hit       = Bool()
  val superpage = Bool()
  val flags     = new TlbFlags
  val ppn       = UInt(20.W)
}

/**
  * Shared Sv32 MMU for the fetch and data ports.
  *
  * Bare translations and TLB hits are forwarded combinationally, preserving the
  * core's original request throughput and M-mode timing. A TLB miss or a
  * permission fault is accepted into a single pending slot; the shared page
  * table walker then fills the TLB or returns a page/access fault. Pending
  * fault responses wait until older memory responses have drained so response
  * order is preserved on both ports. The walker reads page tables through a
  * separate physical PTW port; software is expected to execute sfence.vma
  * (or the core's satp write maintenance flush) after modifying page tables.
  */
class MmuIO(implicit p: HamshotParameter) extends Bundle {
  val imem     = Flipped(new FetchPort)
  val imemPhys = new FetchPort
  val dmem     = Flipped(new DataPort)
  val dmemPhys = new DataPort
  val ptw      = new DataPort

  val csr        = Input(new MmuCsrContext)
  val sfence     = Input(Valid(new SfenceEvent))
  val walkAbort  = Input(Bool())
  val fetchFlush = Input(Bool())
}

class Mmu(implicit p: HamshotParameter) extends Module {
  val io = IO(new MmuIO)

  private val tlbEntries = 8
  private val tlbIdxW    = log2Ceil(tlbEntries)
  private val tlbVpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbPpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbFlags   = Reg(Vec(tlbEntries, new TlbFlags))
  private val tlbAsid    = Reg(Vec(tlbEntries, UInt(9.W)))
  private val tlbSuper   = Reg(Vec(tlbEntries, Bool()))
  private val tlbValid   = RegInit(0.U(tlbEntries.W))
  private val tlbRepl    = RegInit(0.U(tlbIdxW.W))
  private val curAsid    = io.csr.satp(30, 22)

  val priv     = io.csr.priv
  val privM    = priv === Priv.M
  val sum      = io.csr.mstatus(18)
  val mxr      = io.csr.mstatus(19)
  val mprv     = io.csr.mstatus(17)
  val mpp      = io.csr.mstatus(12, 11)
  val dataPriv = Mux(mprv, mpp, priv)

  def lookup(va: UInt): TlbLookup = {
    val res  = Wire(new TlbLookup)
    val vpn  = va(31, 12)
    val hits = VecInit((0 until tlbEntries).map { i =>
      val vpnHit = Mux(
        tlbSuper(i),
        tlbVpn(i)(19, 10) === vpn(19, 10),
        tlbVpn(i) === vpn,
      )
      tlbValid(i) && vpnHit && (tlbFlags(i).g || tlbAsid(i) === curAsid)
    })
    val idx = PriorityEncoder(hits.asUInt)
    res.hit       := hits.asUInt.orR
    res.superpage := tlbSuper(idx)
    res.flags     := tlbFlags(idx)
    res.ppn       := tlbPpn(idx)
    res
  }

  def tlbPhys(tlb: TlbLookup, va: UInt): UInt = {
    val ppn = Mux(
      tlb.superpage,
      Cat(tlb.ppn(19, 10), va(21, 12)),
      tlb.ppn,
    )
    Cat(ppn, va(11, 0))
  }

  def checkPermBase(
      flags:   TlbFlags,
      ctxPriv: UInt,
      ctxSum:  Bool,
      ctxMxr:  Bool,
      isFetch: Bool,
      isWrite: Bool,
  ): Bool = {
    val userOk = Mux(
      ctxPriv === Priv.U,
      flags.u,
      Mux(
        ctxPriv === Priv.S,
        !flags.u || (ctxSum && !isFetch),
        true.B,
      ),
    )
    val accessOk = Mux(
      isFetch,
      flags.x,
      Mux(isWrite, flags.w, flags.r || (ctxMxr && flags.x)),
    )
    userOk && accessOk
  }

  def checkPerm(
      flags:   TlbFlags,
      ctxPriv: UInt,
      ctxSum:  Bool,
      ctxMxr:  Bool,
      isFetch: Bool,
      isWrite: Bool,
  ): Bool =
    checkPermBase(flags, ctxPriv, ctxSum, ctxMxr, isFetch, isWrite) &&
      (!isWrite || flags.d)

  // ---------------------------------------------------------------------------
  // Shared page-table walker
  // ---------------------------------------------------------------------------
  private val sIdle       = 0.U(3.W)
  private val sReq1       = 1.U(3.W)
  private val sWait1      = 2.U(3.W)
  private val sReq0       = 3.U(3.W)
  private val sWait0      = 4.U(3.W)
  private val sWrReq      = 5.U(3.W)
  private val sWrWait     = 6.U(3.W)
  private val wState      = RegInit(sIdle)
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

  val wIsRootResp = wState === sWait1
  val wIsLeafResp = wState === sWait0
  val wReadResp   = (wIsRootResp || wIsLeafResp) && io.ptw.resp.valid
  val wWriteResp  = wState === sWrWait && io.ptw.resp.valid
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
  val wPtePermOk = checkPermBase(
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
  val wPhys      = Mux(wState === sWrWait, wSavedPhys, wPtePhys)
  val wFillEn    = wReadLeafSuccess || wWriteSuccess
  val wFillFlags = Mux(wState === sWrWait, wSavedFlags, wPteFlags)
  val wFillPpn   = Mux(wState === sWrWait, wSavedPpn, wPtePpn20)
  val wFillSuper = Mux(wState === sWrWait, wSavedSuper, wIsRootResp)

  io.ptw.req.valid :=
    (wState === sReq1) || (wState === sReq0) || (wState === sWrReq)
  io.ptw.req.bits.write := wState === sWrReq
  io.ptw.req.bits.addr  := wAddr
  io.ptw.req.bits.wdata := wSavedPte
  io.ptw.req.bits.wstrb :=
    Mux(wState === sWrReq, "b1111".U(4.W), 0.U(4.W))
  io.ptw.req.bits.atomic    := false.B
  io.ptw.req.bits.atomicOp  := 0.U
  io.ptw.req.bits.atomicSrc := 0.U
  io.ptw.resp.ready         :=
    wIsRootResp || wIsLeafResp || wState === sWrWait

  // ---------------------------------------------------------------------------
  // Fetch port
  // ---------------------------------------------------------------------------
  val fPendValid       = RegInit(false.B)
  val fPendWalkReq     = RegInit(false.B)
  val fPendForward     = RegInit(false.B)
  val fPendFault       = RegInit(false.B)
  val fPendPageFault   = RegInit(false.B)
  val fPendVa          = RegInit(0.U(32.W))
  val fPendPhys        = RegInit(0.U(32.W))
  val fPendPriv        = RegInit(0.U(2.W))
  val fEpoch           = RegInit(0.U(4.W))
  val fPendEpoch       = RegInit(0.U(4.W))
  val fOutstanding     = RegInit(0.U(5.W))
  val fOutstandingZero = RegInit(true.B)

  val fLookupValid = RegInit(false.B)
  val fLookupVa    = RegInit(0.U(32.W))
  val fLookupPriv  = RegInit(0.U(2.W))

  val fNeedTranslate  = !privM && io.csr.satp(31)
  val fBlock          = fPendValid || fLookupValid
  val fPendCanForward = fPendValid && fPendForward
  val fPendFaultReady = fPendValid && fPendFault && fOutstandingZero
  val fLookupTlb      = lookup(fLookupVa)
  val fLookupTlbOk    = fLookupTlb.hit &&
    checkPermBase(
      fLookupTlb.flags,
      fLookupPriv,
      false.B,
      false.B,
      true.B,
      false.B,
    )
  val fLookupActive = fLookupValid && !io.fetchFlush

  io.imem.req.ready := !fBlock &&
    (fNeedTranslate || io.imemPhys.req.ready)
  val fLookupFire = io.imem.req.valid && !fBlock && fNeedTranslate
  io.imemPhys.req.valid := (fPendCanForward && !io.fetchFlush) ||
    (io.imem.req.valid && !fBlock && !fNeedTranslate)
  io.imemPhys.req.bits.addr :=
    Mux(fPendCanForward, fPendPhys, io.imem.req.bits.addr)
  val fPhysReqFire = io.imemPhys.req.valid && io.imemPhys.req.ready

  io.imem.resp.valid          := io.imemPhys.resp.valid || fPendFaultReady
  io.imem.resp.bits.inst      := io.imemPhys.resp.bits.inst
  io.imem.resp.bits.fault     := io.imemPhys.resp.bits.fault || fPendFaultReady
  io.imem.resp.bits.pageFault :=
    Mux(fPendFaultReady, fPendPageFault, io.imemPhys.resp.bits.pageFault)
  io.imemPhys.resp.ready := !fPendFaultReady && io.imem.resp.ready
  val fPhysRespFire  = io.imemPhys.resp.valid && io.imemPhys.resp.ready
  val fFaultRespFire = fPendFaultReady && io.imem.resp.ready

  val fOutstandingNext = Mux(
    io.fetchFlush,
    fPhysReqFire.asUInt,
    fOutstanding + fPhysReqFire.asUInt - fPhysRespFire.asUInt,
  )(4, 0)
  fOutstanding     := fOutstandingNext
  fOutstandingZero := fOutstandingNext === 0.U

  // ---------------------------------------------------------------------------
  // Data port
  // ---------------------------------------------------------------------------
  val dPendValid       = RegInit(false.B)
  val dPendWalkReq     = RegInit(false.B)
  val dPendForward     = RegInit(false.B)
  val dPendFault       = RegInit(false.B)
  val dPendPageFault   = RegInit(false.B)
  val dPendVa          = RegInit(0.U(32.W))
  val dPendPhys        = RegInit(0.U(32.W))
  val dPendWrite       = RegInit(false.B)
  val dPendWdata       = RegInit(0.U(32.W))
  val dPendWstrb       = RegInit(0.U(4.W))
  val dPendAtomic      = RegInit(false.B)
  val dPendAtomicOp    = RegInit(0.U(4.W))
  val dPendAtomicSrc   = RegInit(0.U(32.W))
  val dPendPriv        = RegInit(0.U(2.W))
  val dPendSum         = RegInit(false.B)
  val dPendMxr         = RegInit(false.B)
  val dEpoch           = RegInit(0.U(4.W))
  val dPendEpoch       = RegInit(0.U(4.W))
  val dOutstanding     = RegInit(0.U(5.W))
  val dOutstandingZero = RegInit(true.B)

  val dLookupValid     = RegInit(false.B)
  val dLookupVa        = RegInit(0.U(32.W))
  val dLookupWrite     = RegInit(false.B)
  val dLookupWdata     = RegInit(0.U(32.W))
  val dLookupWstrb     = RegInit(0.U(4.W))
  val dLookupAtomic    = RegInit(false.B)
  val dLookupAtomicOp  = RegInit(0.U(4.W))
  val dLookupAtomicSrc = RegInit(0.U(32.W))
  val dLookupPriv      = RegInit(0.U(2.W))
  val dLookupSum       = RegInit(false.B)
  val dLookupMxr       = RegInit(false.B)

  val dNeedTranslate  = dataPriv =/= Priv.M && io.csr.satp(31)
  val dBlock          = dPendValid || dLookupValid
  val dPendCanForward = dPendValid && dPendForward
  val dPendFaultReady = dPendValid && dPendFault && dOutstandingZero
  val dLookupTlb      = lookup(dLookupVa)
  val dLookupTlbOk    = dLookupTlb.hit && checkPermBase(
    dLookupTlb.flags,
    dLookupPriv,
    dLookupSum,
    dLookupMxr,
    false.B,
    dLookupWrite,
  )
  val dLookupNeedD = dLookupWrite && !dLookupTlb.flags.d

  io.dmem.req.ready := !dBlock &&
    (dNeedTranslate || io.dmemPhys.req.ready)
  val dLookupFire = io.dmem.req.valid && !dBlock && dNeedTranslate
  io.dmemPhys.req.valid := dPendCanForward ||
    (io.dmem.req.valid && !dBlock && !dNeedTranslate)
  io.dmemPhys.req.bits      := io.dmem.req.bits
  io.dmemPhys.req.bits.addr :=
    Mux(dPendCanForward, dPendPhys, io.dmem.req.bits.addr)
  io.dmemPhys.req.bits.write :=
    Mux(
      dPendCanForward,
      dPendWrite && !dPendAtomic,
      io.dmem.req.bits.write && !io.dmem.req.bits.atomic,
    )
  io.dmemPhys.req.bits.wdata :=
    Mux(dPendCanForward, dPendWdata, io.dmem.req.bits.wdata)
  io.dmemPhys.req.bits.wstrb :=
    Mux(dPendCanForward, dPendWstrb, io.dmem.req.bits.wstrb)
  io.dmemPhys.req.bits.atomic :=
    Mux(dPendCanForward, dPendAtomic, io.dmem.req.bits.atomic)
  io.dmemPhys.req.bits.atomicOp :=
    Mux(dPendCanForward, dPendAtomicOp, io.dmem.req.bits.atomicOp)
  io.dmemPhys.req.bits.atomicSrc :=
    Mux(dPendCanForward, dPendAtomicSrc, io.dmem.req.bits.atomicSrc)
  val dPhysReqFire = io.dmemPhys.req.valid && io.dmemPhys.req.ready

  io.dmem.resp.valid          := io.dmemPhys.resp.valid || dPendFaultReady
  io.dmem.resp.bits.rdata     := io.dmemPhys.resp.bits.rdata
  io.dmem.resp.bits.fault     := io.dmemPhys.resp.bits.fault || dPendFaultReady
  io.dmem.resp.bits.pageFault :=
    Mux(dPendFaultReady, dPendPageFault, io.dmemPhys.resp.bits.pageFault)
  io.dmemPhys.resp.ready := !dPendFaultReady && io.dmem.resp.ready
  val dPhysRespFire  = io.dmemPhys.resp.valid && io.dmemPhys.resp.ready
  val dFaultRespFire = dPendFaultReady && io.dmem.resp.ready

  val dOutstandingNext =
    dOutstanding + dPhysReqFire.asUInt - dPhysRespFire.asUInt
  dOutstanding     := dOutstandingNext
  dOutstandingZero := dOutstandingNext === 0.U

  // ---------------------------------------------------------------------------
  // Walker arbitration and state transitions
  // ---------------------------------------------------------------------------
  val dWalkWant  = dPendValid && dPendWalkReq
  val fWalkWant  = fPendValid && fPendWalkReq && !io.fetchFlush
  val startData  = wState === sIdle && dWalkWant
  val startFetch = wState === sIdle && !dWalkWant && fWalkWant
  val rootAddr   = Cat(io.csr.satp(19, 0), 0.U(12.W))

  when(wState === sIdle) {
    wAborted := false.B
    when(startData) {
      wOwnerFetch := false.B
      wEpoch      := dPendEpoch
      wVa         := dPendVa
      wPriv       := dPendPriv
      wSum        := dPendSum
      wMxr        := dPendMxr
      wIsWrite    := dPendWrite
      wIsFetch    := false.B
      wAsid       := curAsid
      wAddr       := rootAddr + Cat(0.U(20.W), dPendVa(31, 22), 0.U(2.W))
      wState      := sReq1
    }.elsewhen(startFetch) {
      wOwnerFetch := true.B
      wEpoch      := fPendEpoch
      wVa         := fPendVa
      wPriv       := fPendPriv
      wSum        := false.B
      wMxr        := false.B
      wIsWrite    := false.B
      wIsFetch    := true.B
      wAsid       := curAsid
      wAddr       := rootAddr + Cat(0.U(20.W), fPendVa(31, 22), 0.U(2.W))
      wState      := sReq1
    }
  }.otherwise {
    when(io.sfence.valid || io.walkAbort || (wOwnerFetch && io.fetchFlush)) {
      wAborted := true.B
    }
  }

  when(wState === sReq1 && io.ptw.req.ready) {
    wState := sWait1
  }
  when(wState === sReq0 && io.ptw.req.ready) {
    wState := sWait0
  }
  when(wState === sWrReq && io.ptw.req.ready) {
    wState := sWrWait
  }
  when(wReadResp) {
    when(wReadNonLeafCont) {
      wAddr  := wPteNextAddr
      wState := sReq0
    }.elsewhen(wReadStartWrite) {
      wSavedPte   := wPteUpdated
      wSavedFlags := wUpdatedFlags
      wSavedPhys  := wPtePhys
      wSavedPpn   := wPtePpn20
      wSavedSuper := wIsRootResp
      wState      := sWrReq
    }.otherwise {
      wState := sIdle
    }
  }
  when(wWriteResp) {
    wState := sIdle
  }

  // Fetch pending state update.
  when(io.fetchFlush) {
    fPendValid     := false.B
    fPendWalkReq   := false.B
    fPendForward   := false.B
    fPendFault     := false.B
    fPendPageFault := false.B
    fLookupValid   := false.B
  }.otherwise {
    when(fPendCanForward && fPhysReqFire) {
      fPendValid   := false.B
      fPendForward := false.B
    }
    when(fFaultRespFire) {
      fPendValid     := false.B
      fPendFault     := false.B
      fPendPageFault := false.B
    }
  }
  when(fLookupFire) {
    fLookupValid := true.B
    fLookupVa    := io.imem.req.bits.addr
    fLookupPriv  := priv
  }
  when(fLookupActive) {
    fLookupValid := false.B
    fPendValid   := true.B
    fPendVa      := fLookupVa
    fPendPriv    := fLookupPriv
    fPendEpoch   := fEpoch + 1.U
    fEpoch       := fEpoch + 1.U
    when(!fLookupTlb.hit) {
      fPendWalkReq   := true.B
      fPendForward   := false.B
      fPendFault     := false.B
      fPendPageFault := false.B
    }.elsewhen(fLookupTlbOk) {
      fPendWalkReq   := false.B
      fPendForward   := true.B
      fPendFault     := false.B
      fPendPageFault := false.B
      fPendPhys      := tlbPhys(fLookupTlb, fLookupVa)
    }.otherwise {
      fPendWalkReq   := false.B
      fPendForward   := false.B
      fPendFault     := true.B
      fPendPageFault := true.B
    }
  }
  when(wTerminal && wOwnerFetch && fPendValid &&
    fPendEpoch === wEpoch && !io.fetchFlush) {
    fPendWalkReq := false.B
    when(wSuccess) {
      fPendForward := true.B
      fPendPhys    := wPhys
    }.otherwise {
      fPendFault     := true.B
      fPendPageFault := wFaultPage
    }
  }

  // Data pending state update.
  when(dPendCanForward && dPhysReqFire) {
    dPendValid   := false.B
    dPendForward := false.B
  }
  when(dFaultRespFire) {
    dPendValid     := false.B
    dPendFault     := false.B
    dPendPageFault := false.B
  }
  when(dLookupFire) {
    dLookupValid := true.B
    dLookupVa    := io.dmem.req.bits.addr
    dLookupWrite := io.dmem.req.bits.write ||
      (io.dmem.req.bits.atomic &&
        io.dmem.req.bits.atomicOp =/= AtomicOp.lr.asUInt)
    dLookupWdata     := io.dmem.req.bits.wdata
    dLookupWstrb     := io.dmem.req.bits.wstrb
    dLookupAtomic    := io.dmem.req.bits.atomic
    dLookupAtomicOp  := io.dmem.req.bits.atomicOp
    dLookupAtomicSrc := io.dmem.req.bits.atomicSrc
    dLookupPriv      := dataPriv
    dLookupSum       := sum
    dLookupMxr       := mxr
  }
  when(dLookupValid) {
    dLookupValid   := false.B
    dPendValid     := true.B
    dPendVa        := dLookupVa
    dPendWrite     := dLookupWrite
    dPendWdata     := dLookupWdata
    dPendWstrb     := dLookupWstrb
    dPendAtomic    := dLookupAtomic
    dPendAtomicOp  := dLookupAtomicOp
    dPendAtomicSrc := dLookupAtomicSrc
    dPendPriv      := dLookupPriv
    dPendSum       := dLookupSum
    dPendMxr       := dLookupMxr
    dPendEpoch     := dEpoch + 1.U
    dEpoch         := dEpoch + 1.U
    when(!dLookupTlb.hit) {
      dPendWalkReq   := true.B
      dPendForward   := false.B
      dPendFault     := false.B
      dPendPageFault := false.B
    }.elsewhen(!dLookupTlbOk) {
      dPendWalkReq   := false.B
      dPendForward   := false.B
      dPendFault     := true.B
      dPendPageFault := true.B
    }.elsewhen(dLookupNeedD) {
      dPendWalkReq   := true.B
      dPendForward   := false.B
      dPendFault     := false.B
      dPendPageFault := false.B
    }.otherwise {
      dPendWalkReq   := false.B
      dPendForward   := true.B
      dPendFault     := false.B
      dPendPageFault := false.B
      dPendPhys      := tlbPhys(dLookupTlb, dLookupVa)
    }
  }
  when(wTerminal && !wOwnerFetch && dPendValid && dPendEpoch === wEpoch) {
    dPendWalkReq := false.B
    when(wSuccess) {
      dPendForward := true.B
      dPendPhys    := wPhys
    }.otherwise {
      dPendFault     := true.B
      dPendPageFault := wFaultPage
    }
  }

  // TLB fill and selective SFENCE.VMA invalidation.
  val fillMatch = VecInit((0 until tlbEntries).map { i =>
    val vpnMatch = Mux(
      wFillSuper,
      tlbVpn(i)(19, 10) === wVa(31, 22),
      tlbVpn(i) === wVa(31, 12),
    )
    val asidMatch = Mux(
      tlbFlags(i).g || wFillFlags.g,
      tlbFlags(i).g && wFillFlags.g,
      tlbAsid(i) === wAsid,
    )
    tlbValid(i) && tlbSuper(i) === wFillSuper && vpnMatch && asidMatch
  })
  val fillExisting = fillMatch.asUInt.orR
  val fillIdx = Mux(fillExisting, PriorityEncoder(fillMatch.asUInt), tlbRepl)
  val sfenceClear = VecInit((0 until tlbEntries).map { i =>
    val vaHit = io.sfence.bits.va === 0.U || Mux(
      tlbSuper(i),
      tlbVpn(i)(19, 10) === io.sfence.bits.va(31, 22),
      tlbVpn(i) === io.sfence.bits.va(31, 12),
    )
    val asidHit = io.sfence.bits.asid === 0.U ||
      (!tlbFlags(i).g && tlbAsid(i) === io.sfence.bits.asid)
    tlbValid(i) && vaHit && asidHit
  }).asUInt
  when(io.sfence.valid) {
    tlbValid := tlbValid & ~sfenceClear
    tlbRepl  := 0.U
  }.elsewhen(wFillEn) {
    tlbVpn(fillIdx)   := wVa(31, 12)
    tlbPpn(fillIdx)   := wFillPpn
    tlbFlags(fillIdx) := wFillFlags
    tlbAsid(fillIdx)  := wAsid
    tlbSuper(fillIdx) := wFillSuper
    tlbValid          := tlbValid | (1.U(tlbEntries.W) << fillIdx)
    tlbRepl           := Mux(fillExisting, tlbRepl, tlbRepl + 1.U)
  }
}
