package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.core.MmuCsrContext
import hamshot.isa.AtomicOp
import hamshot.isa.Priv

class MmuDataUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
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
class MmuDataUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new MmuDataUnitIO)

  // CSR Context

  private val priv     = io.csr.priv
  private val sum      = io.csr.mstatus(18)
  private val mxr      = io.csr.mstatus(19)
  private val mprv     = io.csr.mstatus(17)
  private val mpp      = io.csr.mstatus(12, 11)
  private val dataPriv = Mux(mprv, mpp, priv)
  private val curAsid  = io.csr.satp(30, 22)
  private val rootPpn  = io.csr.satp(19, 0)

  // State

  private val pendValid       = RegInit(false.B)
  private val pendWalkReq     = RegInit(false.B)
  private val pendForward     = RegInit(false.B)
  private val pendFault       = RegInit(false.B)
  private val pendPageFault   = RegInit(false.B)
  private val pendVa          = RegInit(0.U(32.W))
  private val pendPhys        = RegInit(0.U(32.W))
  private val pendWrite       = RegInit(false.B)
  private val pendWdata       = RegInit(0.U(32.W))
  private val pendWstrb       = RegInit(0.U(4.W))
  private val pendAtomic      = RegInit(false.B)
  private val pendAtomicOp    = RegInit(0.U(4.W))
  private val pendAtomicSrc   = RegInit(0.U(32.W))
  private val pendPriv        = RegInit(0.U(2.W))
  private val pendSum         = RegInit(false.B)
  private val pendMxr         = RegInit(false.B)
  private val epoch           = RegInit(0.U(4.W))
  private val pendEpoch       = RegInit(0.U(4.W))
  private val outstanding     = RegInit(0.U(5.W))
  private val outstandingZero = RegInit(true.B)

  private val lookupValid     = RegInit(false.B)
  private val lookupVa        = RegInit(0.U(32.W))
  private val lookupWrite     = RegInit(false.B)
  private val lookupWdata     = RegInit(0.U(32.W))
  private val lookupWstrb     = RegInit(0.U(4.W))
  private val lookupAtomic    = RegInit(false.B)
  private val lookupAtomicOp  = RegInit(0.U(4.W))
  private val lookupAtomicSrc = RegInit(0.U(32.W))
  private val lookupPriv      = RegInit(0.U(2.W))
  private val lookupSum       = RegInit(false.B)
  private val lookupMxr       = RegInit(false.B)

  // Lookup & Permission

  private val needTranslate  = dataPriv =/= Priv.M && io.csr.satp(31)
  private val block          = pendValid || lookupValid
  private val pendCanForward = pendValid && pendForward
  private val pendFaultReady = pendValid && pendFault && outstandingZero

  io.tlbLookup.va   := lookupVa
  io.tlbLookup.asid := curAsid
  private val lookupTlb   = io.tlbResult
  private val lookupTlbOk = lookupTlb.hit && MmuUtils.checkPermBase(
    lookupTlb.flags,
    lookupPriv,
    lookupSum,
    lookupMxr,
    false.B,
    lookupWrite,
  )
  private val lookupNeedD = lookupWrite && !lookupTlb.flags.d

  // Request Forwarding

  io.dmem.req.ready := !block &&
    (needTranslate || io.dmemPhys.req.ready)
  private val lookupFire = io.dmem.req.valid && !block && needTranslate
  io.dmemPhys.req.valid := pendCanForward ||
    (io.dmem.req.valid && !block && !needTranslate)
  io.dmemPhys.req.bits      := io.dmem.req.bits
  io.dmemPhys.req.bits.addr :=
    Mux(pendCanForward, pendPhys, io.dmem.req.bits.addr)
  io.dmemPhys.req.bits.write :=
    Mux(
      pendCanForward,
      pendWrite && !pendAtomic,
      io.dmem.req.bits.write && !io.dmem.req.bits.atomic,
    )
  io.dmemPhys.req.bits.wdata :=
    Mux(pendCanForward, pendWdata, io.dmem.req.bits.wdata)
  io.dmemPhys.req.bits.wstrb :=
    Mux(pendCanForward, pendWstrb, io.dmem.req.bits.wstrb)
  io.dmemPhys.req.bits.atomic :=
    Mux(pendCanForward, pendAtomic, io.dmem.req.bits.atomic)
  io.dmemPhys.req.bits.atomicOp :=
    Mux(pendCanForward, pendAtomicOp, io.dmem.req.bits.atomicOp)
  io.dmemPhys.req.bits.atomicSrc :=
    Mux(pendCanForward, pendAtomicSrc, io.dmem.req.bits.atomicSrc)
  private val physReqFire = io.dmemPhys.req.valid && io.dmemPhys.req.ready

  // Response & Outstanding Count

  io.dmem.resp.valid          := io.dmemPhys.resp.valid || pendFaultReady
  io.dmem.resp.bits.rdata     := io.dmemPhys.resp.bits.rdata
  io.dmem.resp.bits.fault     := io.dmemPhys.resp.bits.fault || pendFaultReady
  io.dmem.resp.bits.pageFault :=
    Mux(pendFaultReady, pendPageFault, io.dmemPhys.resp.bits.pageFault)
  io.dmemPhys.resp.ready := !pendFaultReady && io.dmem.resp.ready
  private val physRespFire  = io.dmemPhys.resp.valid && io.dmemPhys.resp.ready
  private val faultRespFire = pendFaultReady && io.dmem.resp.ready

  private val outstandingNext =
    outstanding + physReqFire.asUInt - physRespFire.asUInt
  outstanding     := outstandingNext
  outstandingZero := outstandingNext === 0.U

  // Walker Interface

  io.walkReq.valid        := pendValid && pendWalkReq
  io.walkReq.bits.va      := pendVa
  io.walkReq.bits.priv    := pendPriv
  io.walkReq.bits.sum     := pendSum
  io.walkReq.bits.mxr     := pendMxr
  io.walkReq.bits.isWrite := pendWrite
  io.walkReq.bits.isFetch := false.B
  io.walkReq.bits.asid    := curAsid
  io.walkReq.bits.rootPpn := rootPpn
  io.walkReq.bits.tag     := pendEpoch

  // Sequential Updates

  when(pendCanForward && physReqFire) {
    pendValid   := false.B
    pendForward := false.B
  }
  when(faultRespFire) {
    pendValid     := false.B
    pendFault     := false.B
    pendPageFault := false.B
  }
  when(lookupFire) {
    lookupValid := true.B
    lookupVa    := io.dmem.req.bits.addr
    lookupWrite := io.dmem.req.bits.write ||
      (io.dmem.req.bits.atomic &&
        io.dmem.req.bits.atomicOp =/= AtomicOp.lr.asUInt)
    lookupWdata     := io.dmem.req.bits.wdata
    lookupWstrb     := io.dmem.req.bits.wstrb
    lookupAtomic    := io.dmem.req.bits.atomic
    lookupAtomicOp  := io.dmem.req.bits.atomicOp
    lookupAtomicSrc := io.dmem.req.bits.atomicSrc
    lookupPriv      := dataPriv
    lookupSum       := sum
    lookupMxr       := mxr
  }
  when(lookupValid) {
    lookupValid   := false.B
    pendValid     := true.B
    pendVa        := lookupVa
    pendWrite     := lookupWrite
    pendWdata     := lookupWdata
    pendWstrb     := lookupWstrb
    pendAtomic    := lookupAtomic
    pendAtomicOp  := lookupAtomicOp
    pendAtomicSrc := lookupAtomicSrc
    pendPriv      := lookupPriv
    pendSum       := lookupSum
    pendMxr       := lookupMxr
    pendEpoch     := epoch + 1.U
    epoch         := epoch + 1.U
    when(!lookupTlb.hit) {
      pendWalkReq   := true.B
      pendForward   := false.B
      pendFault     := false.B
      pendPageFault := false.B
    }.elsewhen(!lookupTlbOk) {
      pendWalkReq   := false.B
      pendForward   := false.B
      pendFault     := true.B
      pendPageFault := true.B
    }.elsewhen(lookupNeedD) {
      pendWalkReq   := true.B
      pendForward   := false.B
      pendFault     := false.B
      pendPageFault := false.B
    }.otherwise {
      pendWalkReq   := false.B
      pendForward   := true.B
      pendFault     := false.B
      pendPageFault := false.B
      pendPhys      := MmuUtils.tlbPhys(lookupTlb, lookupVa)
    }
  }
  when(io.walkDone.valid && pendValid &&
    pendEpoch === io.walkDone.bits.tag) {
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
