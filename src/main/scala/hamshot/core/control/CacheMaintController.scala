package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.cache.CacheMaintenanceReq

class CacheMaintControllerIO(implicit p: HamshotParameter) extends Bundle {
  val sysExecNow     = Input(Bool())
  val sysNeedsMaint  = Input(Bool())
  val fenceiNow      = Input(Bool())
  val csrSatpWrite   = Input(Bool())
  val csrExecNow     = Input(Bool())
  val trapValid      = Input(Bool())
  val cacheMaintDone = Input(Bool())

  val cacheMaint = Decoupled(new CacheMaintenanceReq)

  val sysMaintDone     = Output(Bool())
  val csrSatpMaintDone = Output(Bool())
}

/** Cache-maintenance request handshake for system instructions and satp writes. */
class CacheMaintController(implicit p: HamshotParameter) extends Module {
  val io = IO(new CacheMaintControllerIO)

  private val cacheEnabled        = p.L1Cache.I.Enabled || p.L1Cache.D.Enabled
  private val dFlushNeeded        = (!p.L1Cache.D.WriteThrough).B
  private val csrSatpMaintDoneReg = RegInit(false.B)
  private val sysMaintDone        = WireDefault(false.B)

  if (cacheEnabled) {
    val maintBusy      = RegInit(false.B)
    val maintSent      = RegInit(false.B)
    val maintIsFencei  = RegInit(false.B)
    val maintForCsr    = RegInit(false.B)
    val maintDonePulse = maintBusy && maintSent && io.cacheMaintDone
    sysMaintDone := maintDonePulse && !maintForCsr
    val maintTriggerSys =
      io.sysExecNow && io.sysNeedsMaint && !maintBusy
    val maintTriggerCsr =
      io.csrSatpWrite && !csrSatpMaintDoneReg && !maintBusy

    io.cacheMaint.valid            := maintBusy && !maintSent
    io.cacheMaint.bits.flushD      := dFlushNeeded
    io.cacheMaint.bits.waitIdle    := true.B
    io.cacheMaint.bits.invalidateI := maintIsFencei
    when(io.cacheMaint.fire) {
      maintSent := true.B
    }
    when(maintTriggerSys || maintTriggerCsr) {
      maintBusy     := true.B
      maintSent     := false.B
      maintIsFencei := maintTriggerSys && io.fenceiNow
      maintForCsr   := maintTriggerCsr
    }
    when(maintDonePulse) {
      maintBusy := false.B
      maintSent := false.B
      when(maintForCsr) {
        csrSatpMaintDoneReg := true.B
      }
    }
  } else {
    io.cacheMaint.valid            := false.B
    io.cacheMaint.bits.flushD      := false.B
    io.cacheMaint.bits.waitIdle    := false.B
    io.cacheMaint.bits.invalidateI := false.B
  }

  when(io.csrExecNow || io.trapValid) {
    csrSatpMaintDoneReg := false.B
  }
  io.sysMaintDone     := sysMaintDone
  io.csrSatpMaintDone := csrSatpMaintDoneReg
}
