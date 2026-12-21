package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.core.MmuCsrContext
import hamshot.isa.Priv

class MmuFetchUnitIO(implicit p: HamshotParameter) extends Bundle {
  val imem     = Flipped(new FetchPort)
  val imemPhys = new FetchPort

  val csr        = Input(new MmuCsrContext)
  val fetchFlush = Input(Bool())

  val tlbLookup = Output(new TlbLookupReq)
  val tlbResult = Input(new TlbLookup)

  val walkReq  = Output(Valid(new PtwRequest))
  val walkDone = Input(Valid(new PtwResult))
}

/**
  * Fetch-side translation controller.
  *
  * A translated request passes through a one-cycle TLB lookup slot before the
  * pending translation slot. Bare/M-mode requests bypass the TLB and forward
  * directly to the physical fetch port. Fault responses wait until all older
  * physical fetch responses have drained to preserve response ordering.
  */
class MmuFetchUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new MmuFetchUnitIO)

  private val priv    = io.csr.priv
  private val privM   = priv === Priv.M
  private val curAsid = io.csr.satp(30, 22)
  private val rootPpn = io.csr.satp(19, 0)

  private val fPendValid       = RegInit(false.B)
  private val fPendWalkReq     = RegInit(false.B)
  private val fPendForward     = RegInit(false.B)
  private val fPendFault       = RegInit(false.B)
  private val fPendPageFault   = RegInit(false.B)
  private val fPendVa          = RegInit(0.U(32.W))
  private val fPendPhys        = RegInit(0.U(32.W))
  private val fPendPriv        = RegInit(0.U(2.W))
  private val fEpoch           = RegInit(0.U(4.W))
  private val fPendEpoch       = RegInit(0.U(4.W))
  private val fOutstanding     = RegInit(0.U(5.W))
  private val fOutstandingZero = RegInit(true.B)

  private val fLookupValid = RegInit(false.B)
  private val fLookupVa    = RegInit(0.U(32.W))
  private val fLookupPriv  = RegInit(0.U(2.W))

  private val fNeedTranslate  = !privM && io.csr.satp(31)
  private val fBlock          = fPendValid || fLookupValid
  private val fPendCanForward = fPendValid && fPendForward
  private val fPendFaultReady = fPendValid && fPendFault && fOutstandingZero

  io.tlbLookup.va   := fLookupVa
  io.tlbLookup.asid := curAsid
  private val fLookupTlb   = io.tlbResult
  private val fLookupTlbOk = fLookupTlb.hit &&
    MmuUtils.checkPermBase(
      fLookupTlb.flags,
      fLookupPriv,
      false.B,
      false.B,
      true.B,
      false.B,
    )
  private val fLookupActive = fLookupValid && !io.fetchFlush

  io.imem.req.ready := !fBlock &&
    (fNeedTranslate || io.imemPhys.req.ready)
  private val fLookupFire = io.imem.req.valid && !fBlock && fNeedTranslate
  io.imemPhys.req.valid := (fPendCanForward && !io.fetchFlush) ||
    (io.imem.req.valid && !fBlock && !fNeedTranslate)
  io.imemPhys.req.bits.addr :=
    Mux(fPendCanForward, fPendPhys, io.imem.req.bits.addr)
  private val fPhysReqFire = io.imemPhys.req.valid && io.imemPhys.req.ready

  io.imem.resp.valid          := io.imemPhys.resp.valid || fPendFaultReady
  io.imem.resp.bits.inst      := io.imemPhys.resp.bits.inst
  io.imem.resp.bits.fault     := io.imemPhys.resp.bits.fault || fPendFaultReady
  io.imem.resp.bits.pageFault :=
    Mux(fPendFaultReady, fPendPageFault, io.imemPhys.resp.bits.pageFault)
  io.imemPhys.resp.ready := !fPendFaultReady && io.imem.resp.ready
  private val fPhysRespFire  = io.imemPhys.resp.valid && io.imemPhys.resp.ready
  private val fFaultRespFire = fPendFaultReady && io.imem.resp.ready

  private val fOutstandingNext = Mux(
    io.fetchFlush,
    fPhysReqFire.asUInt,
    fOutstanding + fPhysReqFire.asUInt - fPhysRespFire.asUInt,
  )(4, 0)
  fOutstanding     := fOutstandingNext
  fOutstandingZero := fOutstandingNext === 0.U

  io.walkReq.valid        := fPendValid && fPendWalkReq && !io.fetchFlush
  io.walkReq.bits.va      := fPendVa
  io.walkReq.bits.priv    := fPendPriv
  io.walkReq.bits.sum     := false.B
  io.walkReq.bits.mxr     := false.B
  io.walkReq.bits.isWrite := false.B
  io.walkReq.bits.isFetch := true.B
  io.walkReq.bits.asid    := curAsid
  io.walkReq.bits.rootPpn := rootPpn
  io.walkReq.bits.tag     := fPendEpoch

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
      fPendPhys      := MmuUtils.tlbPhys(fLookupTlb, fLookupVa)
    }.otherwise {
      fPendWalkReq   := false.B
      fPendForward   := false.B
      fPendFault     := true.B
      fPendPageFault := true.B
    }
  }
  when(io.walkDone.valid && fPendValid &&
    fPendEpoch === io.walkDone.bits.tag && !io.fetchFlush) {
    fPendWalkReq := false.B
    when(io.walkDone.bits.success) {
      fPendForward := true.B
      fPendPhys    := io.walkDone.bits.phys
    }.otherwise {
      fPendFault     := true.B
      fPendPageFault := io.walkDone.bits.pageFault
    }
  }
}
