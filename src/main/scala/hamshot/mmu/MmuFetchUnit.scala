package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameters
import hamshot.core.MmuCsrContext
import hamshot.isa.Priv

class MmuFetchUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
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
class MmuFetchUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new MmuFetchUnitIO)

  // CSR Context

  private val priv    = io.csr.priv
  private val privM   = priv === Priv.M
  private val curAsid = io.csr.satp(30, 22)
  private val rootPpn = io.csr.satp(19, 0)

  // State

  private val pendValid       = RegInit(false.B)
  private val pendWalkReq     = RegInit(false.B)
  private val pendForward     = RegInit(false.B)
  private val pendFault       = RegInit(false.B)
  private val pendPageFault   = RegInit(false.B)
  private val pendVa          = RegInit(0.U(32.W))
  private val pendPhys        = RegInit(0.U(32.W))
  private val pendPriv        = RegInit(0.U(2.W))
  private val epoch           = RegInit(0.U(4.W))
  private val pendEpoch       = RegInit(0.U(4.W))
  private val outstanding     = RegInit(0.U(5.W))
  private val outstandingZero = RegInit(true.B)

  private val lookupValid = RegInit(false.B)
  private val lookupVa    = RegInit(0.U(32.W))
  private val lookupPriv  = RegInit(0.U(2.W))

  // Lookup & Permission

  private val needTranslate  = !privM && io.csr.satp(31)
  private val block          = pendValid || lookupValid
  private val pendCanForward = pendValid && pendForward
  private val pendFaultReady = pendValid && pendFault && outstandingZero

  io.tlbLookup.va   := lookupVa
  io.tlbLookup.asid := curAsid
  private val lookupTlb   = io.tlbResult
  private val lookupTlbOk = lookupTlb.hit &&
    MmuUtils.checkPermBase(
      lookupTlb.flags,
      lookupPriv,
      false.B,
      false.B,
      true.B,
      false.B,
    )
  private val lookupActive = lookupValid && !io.fetchFlush

  // Request Forwarding

  io.imem.req.ready := !block &&
    (needTranslate || io.imemPhys.req.ready)
  private val lookupFire = io.imem.req.valid && !block && needTranslate
  io.imemPhys.req.valid := (pendCanForward && !io.fetchFlush) ||
    (io.imem.req.valid && !block && !needTranslate)
  io.imemPhys.req.bits.addr :=
    Mux(pendCanForward, pendPhys, io.imem.req.bits.addr)
  private val physReqFire = io.imemPhys.req.valid && io.imemPhys.req.ready

  // Response & Outstanding Count

  io.imem.resp.valid          := io.imemPhys.resp.valid || pendFaultReady
  io.imem.resp.bits.inst      := io.imemPhys.resp.bits.inst
  io.imem.resp.bits.fault     := io.imemPhys.resp.bits.fault || pendFaultReady
  io.imem.resp.bits.pageFault :=
    Mux(pendFaultReady, pendPageFault, io.imemPhys.resp.bits.pageFault)
  io.imemPhys.resp.ready := !pendFaultReady && io.imem.resp.ready
  private val physRespFire  = io.imemPhys.resp.valid && io.imemPhys.resp.ready
  private val faultRespFire = pendFaultReady && io.imem.resp.ready

  private val outstandingNext = Mux(
    io.fetchFlush,
    physReqFire.asUInt,
    outstanding + physReqFire.asUInt - physRespFire.asUInt,
  )(4, 0)
  outstanding     := outstandingNext
  outstandingZero := outstandingNext === 0.U

  // Walker Interface

  io.walkReq.valid        := pendValid && pendWalkReq && !io.fetchFlush
  io.walkReq.bits.va      := pendVa
  io.walkReq.bits.priv    := pendPriv
  io.walkReq.bits.sum     := false.B
  io.walkReq.bits.mxr     := false.B
  io.walkReq.bits.isWrite := false.B
  io.walkReq.bits.isFetch := true.B
  io.walkReq.bits.asid    := curAsid
  io.walkReq.bits.rootPpn := rootPpn
  io.walkReq.bits.tag     := pendEpoch

  // Sequential Updates

  when(io.fetchFlush) {
    pendValid     := false.B
    pendWalkReq   := false.B
    pendForward   := false.B
    pendFault     := false.B
    pendPageFault := false.B
    lookupValid   := false.B
  }.otherwise {
    when(pendCanForward && physReqFire) {
      pendValid   := false.B
      pendForward := false.B
    }
    when(faultRespFire) {
      pendValid     := false.B
      pendFault     := false.B
      pendPageFault := false.B
    }
  }
  when(lookupFire) {
    lookupValid := true.B
    lookupVa    := io.imem.req.bits.addr
    lookupPriv  := priv
  }
  when(lookupActive) {
    lookupValid := false.B
    pendValid   := true.B
    pendVa      := lookupVa
    pendPriv    := lookupPriv
    pendEpoch   := epoch + 1.U
    epoch       := epoch + 1.U
    when(!lookupTlb.hit) {
      pendWalkReq   := true.B
      pendForward   := false.B
      pendFault     := false.B
      pendPageFault := false.B
    }.elsewhen(lookupTlbOk) {
      pendWalkReq   := false.B
      pendForward   := true.B
      pendFault     := false.B
      pendPageFault := false.B
      pendPhys      := MmuUtils.tlbPhys(lookupTlb, lookupVa)
    }.otherwise {
      pendWalkReq   := false.B
      pendForward   := false.B
      pendFault     := true.B
      pendPageFault := true.B
    }
  }
  when(io.walkDone.valid && pendValid &&
    pendEpoch === io.walkDone.bits.tag && !io.fetchFlush) {
    pendWalkReq := false.B
    when(io.walkDone.bits.success) {
      pendForward := true.B
      pendPhys    := io.walkDone.bits.phys
    }.otherwise {
      pendFault     := true.B
      pendPageFault := io.walkDone.bits.pageFault
    }
  }
}
