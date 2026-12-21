package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class MemoryMaintenanceControllerIO(implicit p: HamshotParameters[_])
    extends Bundle {
  val reqValid  = Input(Bool())
  val reqBits   = Input(new CacheMaintenanceReq)
  val reqReady  = Output(Bool())
  val maintDone = Output(Bool())

  val dcacheIdle      = Input(Bool())
  val dSlowBusy       = Input(Bool())
  val dPending        = Input(Bool())
  val dcacheFlushDone = Input(Bool())

  val icacheIdle = Input(Bool())
  val iSlowBusy  = Input(Bool())
  val iPending   = Input(Bool())

  val dcacheFlushReq   = Output(Bool())
  val icacheInvalidate = Output(Bool())
  val maintBlock       = Output(Bool())
}

/** Memory-side cache flush/invalidate maintenance sequencer. */
class MemoryMaintenanceController(implicit p: HamshotParameters[_])
    extends Module {
  val io = IO(new MemoryMaintenanceControllerIO)

  private val iCacheOn = p.L1Cache.I.Enabled
  private val dCacheOn = p.L1Cache.D.Enabled

  private val sIdle        = 0.U(3.W)
  private val sWaitD       = 1.U(3.W)
  private val sFlushD      = 2.U(3.W)
  private val sWaitI       = 3.U(3.W)
  private val sInvalidateI = 4.U(3.W)
  private val sDone        = 5.U(3.W)

  private val state     = RegInit(sIdle)
  private val flushFlag = RegInit(false.B)
  private val invFlag   = RegInit(false.B)

  io.maintBlock       := state =/= sIdle || io.reqValid
  io.reqReady         := state === sIdle
  io.maintDone        := state === sDone
  io.dcacheFlushReq   := state === sFlushD
  io.icacheInvalidate := state === sInvalidateI

  when(io.reqValid && io.reqReady) {
    flushFlag := io.reqBits.flushD && dCacheOn.B
    invFlag   := io.reqBits.invalidateI && iCacheOn.B
    val waitD = dCacheOn.B &&
      (io.reqBits.flushD || io.reqBits.waitIdle)
    state := Mux(
      waitD,
      sWaitD,
      Mux(iCacheOn.B && io.reqBits.invalidateI, sWaitI, sDone),
    )
  }

  switch(state) {
    is(sIdle) {}
    is(sWaitD) {
      when(io.dcacheIdle && !io.dSlowBusy && !io.dPending) {
        state := Mux(
          flushFlag,
          sFlushD,
          Mux(invFlag, sWaitI, sDone),
        )
      }
    }
    is(sFlushD) {
      when(io.dcacheFlushDone) {
        state := Mux(invFlag, sWaitI, sDone)
      }
    }
    is(sWaitI) {
      when(io.icacheIdle && !io.iSlowBusy && !io.iPending) {
        state := sInvalidateI
      }
    }
    is(sInvalidateI) {
      state := sDone
    }
    is(sDone) {
      state := sIdle
    }
  }
}
