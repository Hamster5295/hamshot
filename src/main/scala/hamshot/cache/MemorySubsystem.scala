package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.biu.Biu
import hamshot.biu.BiuClient

class MemorySubsystemIO(implicit p: HamshotParameter) extends Bundle {
  val imem      = Flipped(new FetchPort)
  val dmem      = Flipped(new DataPort)
  val biu       = Vec(Biu.ClientCount, new BiuClient)
  val maint     = Flipped(Decoupled(new CacheMaintenanceReq))
  val maintDone = Output(Bool())
  val iStats    = Output(new CacheStats)
  val dStats    = Output(new CacheStats)
}

/**
  * Core memory path: PMA decode, L1 I/D caches, serialized uncached/fault
  * bypass paths, and cache maintenance orchestration. Cacheable accesses go
  * to the caches; uncached or denied accesses are handled in order only after
  * all older cache transactions have drained.
  */
class MemorySubsystem(implicit p: HamshotParameter) extends Module {
  val io = IO(new MemorySubsystemIO)

  private val pma    = Module(new Pma)
  private val icache = Module(new L1ICache)
  private val dcache = Module(new L1DCache)
  private val ufetch = Module(new UncachedFetch)
  private val udata  = Module(new UncachedData)

  private def attach(dst: BiuClient, src: BiuClient): Unit = {
    dst.req.valid := src.req.valid
    dst.req.bits  := src.req.bits
    src.req.ready := dst.req.ready

    dst.wdata.valid := src.wdata.valid
    dst.wdata.bits  := src.wdata.bits
    src.wdata.ready := dst.wdata.ready

    src.resp.valid := dst.resp.valid
    src.resp.bits  := dst.resp.bits
    dst.resp.ready := src.resp.ready
  }

  attach(io.biu(Biu.IcacheClient), icache.io.biu)
  attach(io.biu(Biu.DcacheClient), dcache.io.biu)
  attach(io.biu(Biu.IUncachedClient), ufetch.io.biu)
  attach(io.biu(Biu.DUncachedClient), udata.io.biu)

  // Prefetch ports are reserved for a future prefetcher and currently idle.
  icache.io.prefetch.valid     := false.B
  icache.io.prefetch.bits.addr := 0.U
  dcache.io.prefetch.valid     := false.B
  dcache.io.prefetch.bits.addr := 0.U

  // PMA decode on the incoming demand requests.
  pma.io.iAddr  := io.imem.req.bits.addr
  pma.io.dAddr  := io.dmem.req.bits.addr
  pma.io.dWrite := io.dmem.req.bits.write

  private val iAllowed   = pma.io.iExec
  private val iCacheable =
    iAllowed && pma.io.iCacheable && p.L1Cache.I.Enabled.B
  private val dAllowed   = pma.io.dAllowed
  private val dCacheable =
    dAllowed && pma.io.dCacheable && p.L1Cache.D.Enabled.B

  // Cache outstanding request counters are used to serialize uncached/fault
  // transactions behind all older cacheable requests.
  private val iOutstanding = RegInit(0.U(4.W))
  private val dOutstanding = RegInit(0.U(4.W))

  // Maintenance controller.
  private val mIdle        = 0.U(3.W)
  private val mWaitD       = 1.U(3.W)
  private val mFlushD      = 2.U(3.W)
  private val mWaitI       = 3.U(3.W)
  private val mInvalidateI = 4.U(3.W)
  private val mDone        = 5.U(3.W)

  private val mState     = RegInit(mIdle)
  private val mFlushFlag = RegInit(false.B)
  private val mInvFlag   = RegInit(false.B)

  private val maintBlock = mState =/= mIdle || io.maint.valid
  io.maint.ready := mState === mIdle
  io.maintDone   := mState === mDone

  when(io.maint.fire) {
    mFlushFlag := io.maint.bits.flushD
    mInvFlag   := io.maint.bits.invalidateI
    mState     := Mux(
      io.maint.bits.flushD,
      mWaitD,
      Mux(io.maint.bits.invalidateI, mWaitI, mDone),
    )
  }

  dcache.io.flushReq   := mState === mFlushD
  icache.io.invalidate := mState === mInvalidateI

  // Instruction path routing.
  private val iSlowActive = ufetch.io.busy
  private val iSlowCanRun = !maintBlock && !ufetch.io.busy &&
    iOutstanding === 0.U && icache.io.idle

  icache.io.imem.req.valid := io.imem.req.valid && iCacheable &&
    !maintBlock && !iSlowActive
  icache.io.imem.req.bits := io.imem.req.bits

  ufetch.io.req.valid := io.imem.req.valid && !iCacheable && iSlowCanRun
  ufetch.io.req.bits  := io.imem.req.bits
  ufetch.io.reqFault  := !iAllowed

  io.imem.req.ready := Mux(
    iCacheable,
    icache.io.imem.req.ready && !maintBlock && !iSlowActive,
    ufetch.io.req.ready && iSlowCanRun,
  )

  private val iCacheReqFire =
    icache.io.imem.req.valid && icache.io.imem.req.ready
  private val iCacheRespFire =
    icache.io.imem.resp.valid && icache.io.imem.resp.ready
  when(iCacheReqFire || iCacheRespFire) {
    iOutstanding :=
      iOutstanding + iCacheReqFire.asUInt - iCacheRespFire.asUInt
  }

  io.imem.resp.valid := Mux(
    iSlowActive,
    ufetch.io.resp.valid,
    icache.io.imem.resp.valid,
  )
  io.imem.resp.bits := Mux(
    iSlowActive,
    ufetch.io.resp.bits,
    icache.io.imem.resp.bits,
  )
  icache.io.imem.resp.ready := !iSlowActive && io.imem.resp.ready
  ufetch.io.resp.ready      := iSlowActive && io.imem.resp.ready

  // Data path routing.
  private val dSlowActive = udata.io.busy
  private val dSlowCanRun = !maintBlock && !udata.io.busy &&
    dOutstanding === 0.U && dcache.io.idle

  dcache.io.dmem.req.valid := io.dmem.req.valid && dCacheable &&
    !maintBlock && !dSlowActive
  dcache.io.dmem.req.bits := io.dmem.req.bits

  udata.io.req.valid := io.dmem.req.valid && !dCacheable && dSlowCanRun
  udata.io.req.bits  := io.dmem.req.bits
  udata.io.reqFault  := !dAllowed

  io.dmem.req.ready := Mux(
    dCacheable,
    dcache.io.dmem.req.ready && !maintBlock && !dSlowActive,
    udata.io.req.ready && dSlowCanRun,
  )

  private val dCacheReqFire =
    dcache.io.dmem.req.valid && dcache.io.dmem.req.ready
  private val dCacheRespFire =
    dcache.io.dmem.resp.valid && dcache.io.dmem.resp.ready
  when(dCacheReqFire || dCacheRespFire) {
    dOutstanding :=
      dOutstanding + dCacheReqFire.asUInt - dCacheRespFire.asUInt
  }

  io.dmem.resp.valid := Mux(
    dSlowActive,
    udata.io.resp.valid,
    dcache.io.dmem.resp.valid,
  )
  io.dmem.resp.bits := Mux(
    dSlowActive,
    udata.io.resp.bits,
    dcache.io.dmem.resp.bits,
  )
  dcache.io.dmem.resp.ready := !dSlowActive && io.dmem.resp.ready
  udata.io.resp.ready       := dSlowActive && io.dmem.resp.ready

  io.iStats := icache.io.stats
  io.dStats := dcache.io.stats

  // Maintenance sequencing.
  switch(mState) {
    is(mIdle) {}
    is(mWaitD) {
      when(dcache.io.idle && !udata.io.busy && dOutstanding === 0.U) {
        mState := mFlushD
      }
    }
    is(mFlushD) {
      when(dcache.io.flushDone) {
        mState := Mux(mInvFlag, mWaitI, mDone)
      }
    }
    is(mWaitI) {
      when(icache.io.idle && !ufetch.io.busy && iOutstanding === 0.U) {
        mState := mInvalidateI
      }
    }
    is(mInvalidateI) {
      mState := mDone
    }
    is(mDone) {
      mState := mIdle
    }
  }
}
