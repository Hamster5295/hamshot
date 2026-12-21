package hamshot.core.ctrl

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.cache.CacheMaintenanceReq

class CacheMaintControllerIO(implicit p: HamshotParameters[_]) extends Bundle {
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
class CacheMaintController(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new CacheMaintControllerIO)

  private val cacheEnabled        = p.L1Cache.I.Enabled || p.L1Cache.D.Enabled
  private val dFlushNeeded        = (!p.L1Cache.D.WriteThrough).B
  private val csrSatpMaintDoneReg = RegInit(false.B)
  private val sysMaintDone        = WireDefault(false.B)

  if (cacheEnabled) {
    val busy      = RegInit(false.B)
    val sent      = RegInit(false.B)
    val isFencei  = RegInit(false.B)
    val forCsr    = RegInit(false.B)
    val donePulse = busy && sent && io.cacheMaintDone
    sysMaintDone := donePulse && !forCsr
    val triggerSys =
      io.sysExecNow && io.sysNeedsMaint && !busy
    val triggerCsr =
      io.csrSatpWrite && !csrSatpMaintDoneReg && !busy

    io.cacheMaint.valid            := busy && !sent
    io.cacheMaint.bits.flushD      := dFlushNeeded
    io.cacheMaint.bits.waitIdle    := true.B
    io.cacheMaint.bits.invalidateI := isFencei
    when(io.cacheMaint.fire) {
      sent := true.B
    }
    when(triggerSys || triggerCsr) {
      busy     := true.B
      sent     := false.B
      isFencei := triggerSys && io.fenceiNow
      forCsr   := triggerCsr
    }
    when(donePulse) {
      busy := false.B
      sent := false.B
      when(forCsr) {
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
