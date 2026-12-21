package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.MmuCsrContext
import hamshot.isa.AtomicOp
import hamshot.isa.Priv

class MmuDataUnitIO(implicit p: HamshotParameter) extends Bundle {
  val dmem     = Flipped(new DataPort)
  val dmemPhys = new DataPort

  val csr = Input(new MmuCsrContext)

  val tlbLookup = Output(new TlbLookupReq)
  val tlbResult = Input(new TlbLookup)

  val walkReq  = Output(Valid(new PtwRequest))
  val walkDone = Input(Valid(new PtwResult))
}

/**
  * Data-side translation controller.
  *
  * A translated data request passes through the registered TLB lookup slot
  * before its pending slot. Writes and non-LR atomics require the TLB D bit;
  * a hit with D clear requests a page-table walk to update the PTE. Fault
  * responses wait for all older physical data responses to drain.
  */
class MmuDataUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new MmuDataUnitIO)

  private val priv     = io.csr.priv
  private val sum      = io.csr.mstatus(18)
  private val mxr      = io.csr.mstatus(19)
  private val mprv     = io.csr.mstatus(17)
  private val mpp      = io.csr.mstatus(12, 11)
  private val dataPriv = Mux(mprv, mpp, priv)
  private val curAsid  = io.csr.satp(30, 22)
  private val rootPpn  = io.csr.satp(19, 0)

  private val dPendValid       = RegInit(false.B)
  private val dPendWalkReq     = RegInit(false.B)
  private val dPendForward     = RegInit(false.B)
  private val dPendFault       = RegInit(false.B)
  private val dPendPageFault   = RegInit(false.B)
  private val dPendVa          = RegInit(0.U(32.W))
  private val dPendPhys        = RegInit(0.U(32.W))
  private val dPendWrite       = RegInit(false.B)
  private val dPendWdata       = RegInit(0.U(32.W))
  private val dPendWstrb       = RegInit(0.U(4.W))
  private val dPendAtomic      = RegInit(false.B)
  private val dPendAtomicOp    = RegInit(0.U(4.W))
  private val dPendAtomicSrc   = RegInit(0.U(32.W))
  private val dPendPriv        = RegInit(0.U(2.W))
  private val dPendSum         = RegInit(false.B)
  private val dPendMxr         = RegInit(false.B)
  private val dEpoch           = RegInit(0.U(4.W))
  private val dPendEpoch       = RegInit(0.U(4.W))
  private val dOutstanding     = RegInit(0.U(5.W))
  private val dOutstandingZero = RegInit(true.B)

  private val dLookupValid     = RegInit(false.B)
  private val dLookupVa        = RegInit(0.U(32.W))
  private val dLookupWrite     = RegInit(false.B)
  private val dLookupWdata     = RegInit(0.U(32.W))
  private val dLookupWstrb     = RegInit(0.U(4.W))
  private val dLookupAtomic    = RegInit(false.B)
  private val dLookupAtomicOp  = RegInit(0.U(4.W))
  private val dLookupAtomicSrc = RegInit(0.U(32.W))
  private val dLookupPriv      = RegInit(0.U(2.W))
  private val dLookupSum       = RegInit(false.B)
  private val dLookupMxr       = RegInit(false.B)

  private val dNeedTranslate  = dataPriv =/= Priv.M && io.csr.satp(31)
  private val dBlock          = dPendValid || dLookupValid
  private val dPendCanForward = dPendValid && dPendForward
  private val dPendFaultReady = dPendValid && dPendFault && dOutstandingZero

  io.tlbLookup.va   := dLookupVa
  io.tlbLookup.asid := curAsid
  private val dLookupTlb   = io.tlbResult
  private val dLookupTlbOk = dLookupTlb.hit && MmuUtils.checkPermBase(
    dLookupTlb.flags,
    dLookupPriv,
    dLookupSum,
    dLookupMxr,
    false.B,
    dLookupWrite,
  )
  private val dLookupNeedD = dLookupWrite && !dLookupTlb.flags.d

  io.dmem.req.ready := !dBlock &&
    (dNeedTranslate || io.dmemPhys.req.ready)
  private val dLookupFire = io.dmem.req.valid && !dBlock && dNeedTranslate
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
  private val dPhysReqFire = io.dmemPhys.req.valid && io.dmemPhys.req.ready

  io.dmem.resp.valid          := io.dmemPhys.resp.valid || dPendFaultReady
  io.dmem.resp.bits.rdata     := io.dmemPhys.resp.bits.rdata
  io.dmem.resp.bits.fault     := io.dmemPhys.resp.bits.fault || dPendFaultReady
  io.dmem.resp.bits.pageFault :=
    Mux(dPendFaultReady, dPendPageFault, io.dmemPhys.resp.bits.pageFault)
  io.dmemPhys.resp.ready := !dPendFaultReady && io.dmem.resp.ready
  private val dPhysRespFire  = io.dmemPhys.resp.valid && io.dmemPhys.resp.ready
  private val dFaultRespFire = dPendFaultReady && io.dmem.resp.ready

  private val dOutstandingNext =
    dOutstanding + dPhysReqFire.asUInt - dPhysRespFire.asUInt
  dOutstanding     := dOutstandingNext
  dOutstandingZero := dOutstandingNext === 0.U

  io.walkReq.valid        := dPendValid && dPendWalkReq
  io.walkReq.bits.va      := dPendVa
  io.walkReq.bits.priv    := dPendPriv
  io.walkReq.bits.sum     := dPendSum
  io.walkReq.bits.mxr     := dPendMxr
  io.walkReq.bits.isWrite := dPendWrite
  io.walkReq.bits.isFetch := false.B
  io.walkReq.bits.asid    := curAsid
  io.walkReq.bits.rootPpn := rootPpn
  io.walkReq.bits.tag     := dPendEpoch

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
  when(io.walkDone.valid && dPendValid &&
    dPendEpoch === io.walkDone.bits.tag) {
    dPendWalkReq := false.B
    when(io.walkDone.bits.success) {
      dPendForward := true.B
      dPendPhys    := io.walkDone.bits.phys
    }.otherwise {
      dPendFault     := true.B
      dPendPageFault := io.walkDone.bits.pageFault
    }
  }
}
