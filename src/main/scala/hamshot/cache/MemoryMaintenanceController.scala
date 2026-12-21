package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class MemoryMaintenanceControllerIO(implicit p: HamshotParameter)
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
class MemoryMaintenanceController(implicit p: HamshotParameter) extends Module {
  val io = IO(new MemoryMaintenanceControllerIO)

  private val iCacheOn = p.L1Cache.I.Enabled
  private val dCacheOn = p.L1Cache.D.Enabled

  private val sMaintIdle        = 0.U(3.W)
  private val sMaintWaitD       = 1.U(3.W)
  private val sMaintFlushD      = 2.U(3.W)
  private val sMaintWaitI       = 3.U(3.W)
  private val sMaintInvalidateI = 4.U(3.W)
  private val sMaintDone        = 5.U(3.W)

  private val mState     = RegInit(sMaintIdle)
  private val mFlushFlag = RegInit(false.B)
  private val mInvFlag   = RegInit(false.B)

  io.maintBlock       := mState =/= sMaintIdle || io.reqValid
  io.reqReady         := mState === sMaintIdle
  io.maintDone        := mState === sMaintDone
  io.dcacheFlushReq   := mState === sMaintFlushD
  io.icacheInvalidate := mState === sMaintInvalidateI

  when(io.reqValid && io.reqReady) {
    mFlushFlag := io.reqBits.flushD && dCacheOn.B
    mInvFlag   := io.reqBits.invalidateI && iCacheOn.B
    val waitD = dCacheOn.B &&
      (io.reqBits.flushD || io.reqBits.waitIdle)
    mState := Mux(
      waitD,
      sMaintWaitD,
      Mux(iCacheOn.B && io.reqBits.invalidateI, sMaintWaitI, sMaintDone),
    )
  }

  switch(mState) {
    is(sMaintIdle) {}
    is(sMaintWaitD) {
      when(io.dcacheIdle && !io.dSlowBusy && !io.dPending) {
        mState := Mux(
          mFlushFlag,
          sMaintFlushD,
          Mux(mInvFlag, sMaintWaitI, sMaintDone),
        )
      }
    }
    is(sMaintFlushD) {
      when(io.dcacheFlushDone) {
        mState := Mux(mInvFlag, sMaintWaitI, sMaintDone)
      }
    }
    is(sMaintWaitI) {
      when(io.icacheIdle && !io.iSlowBusy && !io.iPending) {
        mState := sMaintInvalidateI
      }
    }
    is(sMaintInvalidateI) {
      mState := sMaintDone
    }
    is(sMaintDone) {
      mState := sMaintIdle
    }
  }
}
