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
import hamshot.isa.Priv

/** Cached leaf permission bits stored in the unified TLB. */
class TlbFlags extends Bundle {
  val r = Bool()
  val w = Bool()
  val x = Bool()
  val u = Bool()
  val d = Bool()
}

class TlbLookup extends Bundle {
  val hit   = Bool()
  val flags = new TlbFlags
  val ppn   = UInt(20.W)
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

  val priv       = Input(UInt(2.W))
  val satp       = Input(UInt(32.W))
  val mstatus    = Input(UInt(32.W))
  val tlbFlush   = Input(Bool())
  val fetchFlush = Input(Bool())
}

class Mmu(implicit p: HamshotParameter) extends Module {
  val io = IO(new MmuIO)

  private val tlbEntries = 16
  private val tlbIdxW    = log2Ceil(tlbEntries)
  private val tlbVpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbPpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbFlags   = Reg(Vec(tlbEntries, new TlbFlags))
  private val tlbValid   = RegInit(0.U(tlbEntries.W))
  private val tlbRepl    = RegInit(0.U(tlbIdxW.W))

  val priv     = io.priv
  val privM    = priv === Priv.M
  val sum      = io.mstatus(18)
  val mxr      = io.mstatus(19)
  val mprv     = io.mstatus(17)
  val mpp      = io.mstatus(12, 11)
  val dataPriv = Mux(mprv, mpp, priv)

  def lookup(va: UInt): TlbLookup = {
    val res  = Wire(new TlbLookup)
    val vpn  = va(31, 12)
    val hits =
      VecInit((0 until tlbEntries).map(i => tlbValid(i) && tlbVpn(i) === vpn))
    val idx = PriorityEncoder(hits.asUInt)
    res.hit   := hits.asUInt.orR
    res.flags := tlbFlags(idx)
    res.ppn   := tlbPpn(idx)
    res
  }

  def checkPerm(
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
      Mux(isWrite, flags.w && flags.d, flags.r || (ctxMxr && flags.x)),
    )
    userOk && accessOk
  }

  // ---------------------------------------------------------------------------
  // Shared page-table walker
  // ---------------------------------------------------------------------------
  private val wIdle       = 0.U(3.W)
  private val wReq1       = 1.U(3.W)
  private val wWait1      = 2.U(3.W)
  private val wReq0       = 3.U(3.W)
  private val wWait0      = 4.U(3.W)
  private val wState      = RegInit(wIdle)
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

  val wIsRootResp   = wState === wWait1
  val wIsLeafResp   = wState === wWait0
  val wAtResponse   = wIsRootResp || wIsLeafResp
  val wRespPte      = io.ptw.resp.bits.rdata
  val wPteV         = wRespPte(0)
  val wPteR         = wRespPte(1)
  val wPteW         = wRespPte(2)
  val wPteX         = wRespPte(3)
  val wPteU         = wRespPte(4)
  val wPteA         = wRespPte(6)
  val wPteD         = wRespPte(7)
  val wPteLeaf      = wPteR || wPteX
  val wPteBadRW     = !wPteV || (!wPteR && wPteW)
  val wRootLeafBad  = wPteLeaf && ((wRespPte(19, 10) =/= 0.U) || !wPteA)
  val wRootPtrBad   = !wPteLeaf && (wPteD || wPteA || wPteU)
  val wLeafBad      = !wPteLeaf || !wPteA
  val wPtePageFault = Mux(
    wIsRootResp,
    wPteBadRW || Mux(wPteLeaf, wRootLeafBad, wRootPtrBad),
    wPteBadRW || wLeafBad,
  )
  val wPteAccessFault = io.ptw.resp.bits.fault
  val wPteFlags       = Wire(new TlbFlags)
  wPteFlags.r := wPteR
  wPteFlags.w := wPteW
  wPteFlags.x := wPteX
  wPteFlags.u := wPteU
  wPteFlags.d := wPteD
  val wPtePermOk = checkPerm(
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
    Cat(wRespPte(29, 20), wVa(21, 12)),
    wRespPte(29, 10),
  )
  val wPteNextAddr = Cat(wRespPte(29, 10), wVa(21, 12), 0.U(2.W))

  val wDoneResp  = wAtResponse && io.ptw.resp.valid
  val wCancel    = wAborted || io.tlbFlush || (wOwnerFetch && io.fetchFlush)
  val wLeafValid = wDoneResp && !wCancel && !wPteAccessFault &&
    !wPtePageFault && wPteLeaf
  val wSuccess   = wLeafValid && wPtePermOk
  val wFaultPage = wDoneResp && !wCancel && !wPteAccessFault &&
    (wPtePageFault || (wLeafValid && !wPtePermOk))
  val wFaultAccess = wDoneResp && !wCancel && wPteAccessFault
  val wContinue    = wDoneResp && !wCancel && !wPteAccessFault &&
    !wPtePageFault && !wPteLeaf
  val wTerminal = wDoneResp && !wCancel && !wContinue
  val wFillEn   = wLeafValid

  io.ptw.req.valid      := (wState === wReq1) || (wState === wReq0)
  io.ptw.req.bits.write := false.B
  io.ptw.req.bits.addr  := wAddr
  io.ptw.req.bits.wdata := 0.U
  io.ptw.req.bits.wstrb := 0.U
  io.ptw.resp.ready     := wAtResponse

  // ---------------------------------------------------------------------------
  // Fetch port
  // ---------------------------------------------------------------------------
  val fPendValid     = RegInit(false.B)
  val fPendWalkReq   = RegInit(false.B)
  val fPendForward   = RegInit(false.B)
  val fPendFault     = RegInit(false.B)
  val fPendPageFault = RegInit(false.B)
  val fPendVa        = RegInit(0.U(32.W))
  val fPendPhys      = RegInit(0.U(32.W))
  val fPendPriv      = RegInit(0.U(2.W))
  val fEpoch         = RegInit(0.U(4.W))
  val fPendEpoch     = RegInit(0.U(4.W))
  val fOutstanding   = RegInit(0.U(5.W))

  val fLookupValid = RegInit(false.B)
  val fLookupVa    = RegInit(0.U(32.W))
  val fLookupPriv  = RegInit(0.U(2.W))

  val fNeedTranslate  = !privM && io.satp(31)
  val fBlock          = (fPendValid || fLookupValid) && !io.fetchFlush
  val fPendCanForward = fPendValid && fPendForward && !io.fetchFlush
  val fPendFaultReady = fPendValid && fPendFault &&
    (fOutstanding === 0.U)
  val fDirectForward = !fBlock && !fNeedTranslate
  val fCanLookup     = !fBlock && fNeedTranslate
  val fLookupFire    = fCanLookup && io.imem.req.valid
  val fLookupTlb     = lookup(fLookupVa)
  val fLookupTlbOk   = fLookupTlb.hit &&
    checkPerm(fLookupTlb.flags, fLookupPriv, false.B, false.B, true.B, false.B)
  val fLookupActive = fLookupValid && !io.fetchFlush

  io.imemPhys.req.valid := fPendCanForward ||
    (fDirectForward && io.imem.req.valid)
  io.imemPhys.req.bits.addr :=
    Mux(fPendCanForward, fPendPhys, io.imem.req.bits.addr)
  io.imem.req.ready := Mux(
    fBlock,
    false.B,
    Mux(fNeedTranslate, true.B, io.imemPhys.req.ready),
  )
  val fPhysReqFire = io.imemPhys.req.valid && io.imemPhys.req.ready

  val fFaultBits = WireDefault(0.U.asTypeOf(new FetchResp))
  fFaultBits.inst      := 0.U
  fFaultBits.fault     := true.B
  fFaultBits.pageFault := fPendPageFault
  io.imem.resp.valid   := Mux(fPendFaultReady, true.B, io.imemPhys.resp.valid)
  io.imem.resp.bits := Mux(fPendFaultReady, fFaultBits, io.imemPhys.resp.bits)
  io.imemPhys.resp.ready := !fPendFaultReady && io.imem.resp.ready
  val fPhysRespFire  = io.imemPhys.resp.valid && io.imemPhys.resp.ready
  val fFaultRespFire = fPendFaultReady && io.imem.resp.ready

  when(io.fetchFlush) {
    fOutstanding := Mux(fPhysReqFire, 1.U, 0.U)
  }.otherwise {
    fOutstanding :=
      fOutstanding + fPhysReqFire.asUInt - fPhysRespFire.asUInt
  }

  // ---------------------------------------------------------------------------
  // Data port
  // ---------------------------------------------------------------------------
  val dPendValid     = RegInit(false.B)
  val dPendWalkReq   = RegInit(false.B)
  val dPendForward   = RegInit(false.B)
  val dPendFault     = RegInit(false.B)
  val dPendPageFault = RegInit(false.B)
  val dPendVa        = RegInit(0.U(32.W))
  val dPendPhys      = RegInit(0.U(32.W))
  val dPendWrite     = RegInit(false.B)
  val dPendWdata     = RegInit(0.U(32.W))
  val dPendWstrb     = RegInit(0.U(4.W))
  val dPendPriv      = RegInit(0.U(2.W))
  val dPendSum       = RegInit(false.B)
  val dPendMxr       = RegInit(false.B)
  val dEpoch         = RegInit(0.U(4.W))
  val dPendEpoch     = RegInit(0.U(4.W))
  val dOutstanding   = RegInit(0.U(5.W))

  val dLookupValid = RegInit(false.B)
  val dLookupVa    = RegInit(0.U(32.W))
  val dLookupWrite = RegInit(false.B)
  val dLookupWdata = RegInit(0.U(32.W))
  val dLookupWstrb = RegInit(0.U(4.W))
  val dLookupPriv  = RegInit(0.U(2.W))
  val dLookupSum   = RegInit(false.B)
  val dLookupMxr   = RegInit(false.B)

  val dNeedTranslate  = dataPriv =/= Priv.M && io.satp(31)
  val dBlock          = dPendValid || dLookupValid
  val dPendCanForward = dPendValid && dPendForward
  val dPendFaultReady = dPendValid && dPendFault && (dOutstanding === 0.U)
  val dDirectForward  = !dBlock && !dNeedTranslate
  val dCanLookup      = !dBlock && dNeedTranslate
  val dLookupFire     = dCanLookup && io.dmem.req.valid
  val dLookupTlb      = lookup(dLookupVa)
  val dLookupTlbOk    = dLookupTlb.hit && checkPerm(
    dLookupTlb.flags,
    dLookupPriv,
    dLookupSum,
    dLookupMxr,
    false.B,
    dLookupWrite,
  )

  io.dmemPhys.req.valid := dPendCanForward ||
    (dDirectForward && io.dmem.req.valid)
  io.dmemPhys.req.bits      := io.dmem.req.bits
  io.dmemPhys.req.bits.addr :=
    Mux(dPendCanForward, dPendPhys, io.dmem.req.bits.addr)
  io.dmemPhys.req.bits.write :=
    Mux(dPendCanForward, dPendWrite, io.dmem.req.bits.write)
  io.dmemPhys.req.bits.wdata :=
    Mux(dPendCanForward, dPendWdata, io.dmem.req.bits.wdata)
  io.dmemPhys.req.bits.wstrb :=
    Mux(dPendCanForward, dPendWstrb, io.dmem.req.bits.wstrb)

  io.dmem.req.ready := Mux(
    dBlock,
    false.B,
    Mux(dNeedTranslate, true.B, io.dmemPhys.req.ready),
  )
  val dPhysReqFire = io.dmemPhys.req.valid && io.dmemPhys.req.ready

  val dFaultBits = WireDefault(0.U.asTypeOf(new DataResp))
  dFaultBits.rdata     := 0.U
  dFaultBits.fault     := true.B
  dFaultBits.pageFault := dPendPageFault
  io.dmem.resp.valid   := Mux(dPendFaultReady, true.B, io.dmemPhys.resp.valid)
  io.dmem.resp.bits := Mux(dPendFaultReady, dFaultBits, io.dmemPhys.resp.bits)
  io.dmemPhys.resp.ready := !dPendFaultReady && io.dmem.resp.ready
  val dPhysRespFire  = io.dmemPhys.resp.valid && io.dmemPhys.resp.ready
  val dFaultRespFire = dPendFaultReady && io.dmem.resp.ready

  dOutstanding :=
    dOutstanding + dPhysReqFire.asUInt - dPhysRespFire.asUInt

  // ---------------------------------------------------------------------------
  // Walker arbitration and state transitions
  // ---------------------------------------------------------------------------
  val dWalkWant  = dPendValid && dPendWalkReq
  val fWalkWant  = fPendValid && fPendWalkReq && !io.fetchFlush
  val startData  = wState === wIdle && dWalkWant
  val startFetch = wState === wIdle && !dWalkWant && fWalkWant
  val rootAddr   = Cat(io.satp(19, 0), 0.U(12.W))

  when(wState === wIdle) {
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
      wAddr       := rootAddr + Cat(0.U(20.W), dPendVa(31, 22), 0.U(2.W))
      wState      := wReq1
    }.elsewhen(startFetch) {
      wOwnerFetch := true.B
      wEpoch      := fPendEpoch
      wVa         := fPendVa
      wPriv       := fPendPriv
      wSum        := false.B
      wMxr        := false.B
      wIsWrite    := false.B
      wIsFetch    := true.B
      wAddr       := rootAddr + Cat(0.U(20.W), fPendVa(31, 22), 0.U(2.W))
      wState      := wReq1
    }
  }.otherwise {
    when(io.tlbFlush || (wOwnerFetch && io.fetchFlush)) {
      wAborted := true.B
    }
  }

  when(wState === wReq1 && io.ptw.req.ready) {
    wState := wWait1
  }
  when(wState === wReq0 && io.ptw.req.ready) {
    wState := wWait0
  }
  when(wAtResponse && io.ptw.resp.valid) {
    when(wContinue) {
      wAddr  := wPteNextAddr
      wState := wReq0
    }.otherwise {
      wState := wIdle
    }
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
      fPendPhys      := Cat(fLookupTlb.ppn, fLookupVa(11, 0))
    }.otherwise {
      fPendWalkReq   := false.B
      fPendForward   := false.B
      fPendFault     := true.B
      fPendPageFault := true.B
    }
  }
  when(wTerminal && wOwnerFetch && fPendValid &&
    fPendEpoch === wEpoch) {
    fPendWalkReq := false.B
    when(wSuccess) {
      fPendForward := true.B
      fPendPhys    := wPtePhys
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
    dLookupWrite := io.dmem.req.bits.write
    dLookupWdata := io.dmem.req.bits.wdata
    dLookupWstrb := io.dmem.req.bits.wstrb
    dLookupPriv  := dataPriv
    dLookupSum   := sum
    dLookupMxr   := mxr
  }
  when(dLookupValid) {
    dLookupValid := false.B
    dPendValid   := true.B
    dPendVa      := dLookupVa
    dPendWrite   := dLookupWrite
    dPendWdata   := dLookupWdata
    dPendWstrb   := dLookupWstrb
    dPendPriv    := dLookupPriv
    dPendSum     := dLookupSum
    dPendMxr     := dLookupMxr
    dPendEpoch   := dEpoch + 1.U
    dEpoch       := dEpoch + 1.U
    when(!dLookupTlb.hit) {
      dPendWalkReq   := true.B
      dPendForward   := false.B
      dPendFault     := false.B
      dPendPageFault := false.B
    }.elsewhen(dLookupTlbOk) {
      dPendWalkReq   := false.B
      dPendForward   := true.B
      dPendFault     := false.B
      dPendPageFault := false.B
      dPendPhys      := Cat(dLookupTlb.ppn, dLookupVa(11, 0))
    }.otherwise {
      dPendWalkReq   := false.B
      dPendForward   := false.B
      dPendFault     := true.B
      dPendPageFault := true.B
    }
  }
  when(wTerminal && !wOwnerFetch && dPendValid &&
    dPendEpoch === wEpoch) {
    dPendWalkReq := false.B
    when(wSuccess) {
      dPendForward := true.B
      dPendPhys    := wPtePhys
    }.otherwise {
      dPendFault     := true.B
      dPendPageFault := wFaultPage
    }
  }

  // TLB fill and invalidation have priority over walker results.
  when(io.tlbFlush) {
    tlbValid := 0.U
    tlbRepl  := 0.U
  }.elsewhen(wFillEn) {
    tlbVpn(tlbRepl)   := wVa(31, 12)
    tlbPpn(tlbRepl)   := wPtePpn20
    tlbFlags(tlbRepl) := wPteFlags
    tlbValid          := tlbValid | (1.U(tlbEntries.W) << tlbRepl)
    tlbRepl           := tlbRepl + 1.U
  }
}
