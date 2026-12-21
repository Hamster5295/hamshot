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

  private val tlb     = Module(new MmuTlb)
  private val walker  = Module(new PageTableWalker)
  private val curAsid = io.csr.satp(30, 22)

  val priv     = io.csr.priv
  val privM    = priv === Priv.M
  val sum      = io.csr.mstatus(18)
  val mxr      = io.csr.mstatus(19)
  val mprv     = io.csr.mstatus(17)
  val mpp      = io.csr.mstatus(12, 11)
  val dataPriv = Mux(mprv, mpp, priv)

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
  tlb.io.lookupFetch.va   := fLookupVa
  tlb.io.lookupFetch.asid := curAsid
  val fLookupTlb   = tlb.io.fetchResult
  val fLookupTlbOk = fLookupTlb.hit &&
    MmuUtils.checkPermBase(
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
  tlb.io.lookupData.va   := dLookupVa
  tlb.io.lookupData.asid := curAsid
  val dLookupTlb   = tlb.io.dataResult
  val dLookupTlbOk = dLookupTlb.hit && MmuUtils.checkPermBase(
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
  // Walker arbitration
  // ---------------------------------------------------------------------------
  val dWalkWant = dPendValid && dPendWalkReq
  val fWalkWant = fPendValid && fPendWalkReq && !io.fetchFlush

  val dPtwReq = Wire(new PtwRequest)
  dPtwReq.va      := dPendVa
  dPtwReq.priv    := dPendPriv
  dPtwReq.sum     := dPendSum
  dPtwReq.mxr     := dPendMxr
  dPtwReq.isWrite := dPendWrite
  dPtwReq.isFetch := false.B
  dPtwReq.asid    := curAsid
  dPtwReq.rootPpn := io.csr.satp(19, 0)
  dPtwReq.tag     := dPendEpoch

  val fPtwReq = Wire(new PtwRequest)
  fPtwReq.va      := fPendVa
  fPtwReq.priv    := fPendPriv
  fPtwReq.sum     := false.B
  fPtwReq.mxr     := false.B
  fPtwReq.isWrite := false.B
  fPtwReq.isFetch := true.B
  fPtwReq.asid    := curAsid
  fPtwReq.rootPpn := io.csr.satp(19, 0)
  fPtwReq.tag     := fPendEpoch

  walker.io.start.valid := dWalkWant || fWalkWant
  walker.io.start.bits  := Mux(dWalkWant, dPtwReq, fPtwReq)
  walker.io.sfence      := io.sfence
  walker.io.walkAbort   := io.walkAbort
  walker.io.fetchFlush  := io.fetchFlush
  io.ptw <> walker.io.ptw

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
      fPendPhys      := MmuUtils.tlbPhys(fLookupTlb, fLookupVa)
    }.otherwise {
      fPendWalkReq   := false.B
      fPendForward   := false.B
      fPendFault     := true.B
      fPendPageFault := true.B
    }
  }
  when(walker.io.result.valid && walker.io.result.bits.isFetch &&
    fPendValid && fPendEpoch === walker.io.result.bits.tag &&
    !io.fetchFlush) {
    fPendWalkReq := false.B
    when(walker.io.result.bits.success) {
      fPendForward := true.B
      fPendPhys    := walker.io.result.bits.phys
    }.otherwise {
      fPendFault     := true.B
      fPendPageFault := walker.io.result.bits.pageFault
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
      dPendPhys      := MmuUtils.tlbPhys(dLookupTlb, dLookupVa)
    }
  }
  when(walker.io.result.valid && !walker.io.result.bits.isFetch &&
    dPendValid && dPendEpoch === walker.io.result.bits.tag) {
    dPendWalkReq := false.B
    when(walker.io.result.bits.success) {
      dPendForward := true.B
      dPendPhys    := walker.io.result.bits.phys
    }.otherwise {
      dPendFault     := true.B
      dPendPageFault := walker.io.result.bits.pageFault
    }
  }

  // TLB fill and selective SFENCE.VMA invalidation.
  tlb.io.fill.valid := walker.io.result.valid && walker.io.result.bits.success
  tlb.io.fill.bits  := walker.io.result.bits.fill
  tlb.io.sfence     := io.sfence

}
