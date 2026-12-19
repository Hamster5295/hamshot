package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.DataReq
import hamshot.DataResp
import hamshot.FetchPort
import hamshot.FetchReq
import hamshot.FetchResp
import hamshot.HamshotParameter
import hamshot.biu.Biu
import hamshot.biu.BiuClient
import hamshot.biu.BiuRequest
import hamshot.biu.BiuWriteData

class MemorySubsystemIO(implicit p: HamshotParameter) extends Bundle {
  val imem             = Flipped(new FetchPort)
  val dmem             = Flipped(new DataPort)
  val ptw              = Flipped(new DataPort)
  val biu              = Vec(Biu.ClientCount, new BiuClient)
  val iSnoop           = Flipped(Decoupled(new CacheSnoopReq))
  val dSnoop           = Flipped(Decoupled(new CacheSnoopReq))
  val maint            = Flipped(Decoupled(new CacheMaintenanceReq))
  val maintDone        = Output(Bool())
  val iStats           = Output(new CacheStats)
  val dStats           = Output(new CacheStats)
  val ifetchFlush      = Input(Bool())
  val ifetchFlushReady = Output(Bool())
}

/**
  * Core memory path: PMA decode, optional L1 I/D caches, serialized
  * uncached/fault bypass paths, and cache maintenance orchestration.
  *
  * When a cache is disabled it is not instantiated at all; its routing is
  * constant-folded to the uncached path, keeping the cacheless build free of
  * cache storage, pipeline registers, statistics and maintenance work.
  */
class MemorySubsystem(implicit p: HamshotParameter) extends Module {
  val io = IO(new MemorySubsystemIO)

  private val pma     = Module(new Pma)
  private val ufetch  = Module(new UncachedFetch)
  private val udata   = Module(new UncachedData)
  private val ptwData = Module(new UncachedData)

  private val iCacheOn = p.L1Cache.I.Enabled
  private val dCacheOn = p.L1Cache.D.Enabled
  private val icache   =
    if (iCacheOn) Some(Module(new L1ICache)) else None
  private val dcache =
    if (dCacheOn) Some(Module(new L1DCache)) else None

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

  private def tieIdle(dst: BiuClient): Unit = {
    dst.req.valid   := false.B
    dst.req.bits    := 0.U.asTypeOf(new BiuRequest)
    dst.wdata.valid := false.B
    dst.wdata.bits  := 0.U.asTypeOf(new BiuWriteData)
    dst.resp.ready  := false.B
  }

  icache.foreach(c => attach(io.biu(Biu.IcacheClient), c.io.biu))
  dcache.foreach(c => attach(io.biu(Biu.DcacheClient), c.io.biu))
  if (!iCacheOn) tieIdle(io.biu(Biu.IcacheClient))
  if (!dCacheOn) tieIdle(io.biu(Biu.DcacheClient))

  icache.foreach(c => c.io.snoop <> io.iSnoop)
  dcache.foreach(c => c.io.snoop <> io.dSnoop)
  if (!iCacheOn) {
    io.iSnoop.ready := true.B
  }
  if (!dCacheOn) {
    io.dSnoop.ready := true.B
  }
  attach(io.biu(Biu.IUncachedClient), ufetch.io.biu)
  attach(io.biu(Biu.DUncachedClient), udata.io.biu)
  attach(io.biu(Biu.PtwClient), ptwData.io.biu)

  // PMA decode on the incoming demand requests.
  pma.io.iAddr  := io.imem.req.bits.addr
  pma.io.dAddr  := io.dmem.req.bits.addr
  pma.io.dWrite := io.dmem.req.bits.write
  pma.io.pAddr  := io.ptw.req.bits.addr
  pma.io.pWrite := io.ptw.req.bits.write

  private val iAllowed   = pma.io.iExec
  private val iCacheable = pma.io.iCacheable && iCacheOn.B
  private val dAllowed   = pma.io.dAllowed
  private val dCacheable = dAllowed && pma.io.dCacheable && dCacheOn.B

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
    mFlushFlag := io.maint.bits.flushD && dCacheOn.B
    mInvFlag   := io.maint.bits.invalidateI && iCacheOn.B
    val waitD = dCacheOn.B &&
      (io.maint.bits.flushD || io.maint.bits.waitIdle)
    mState := Mux(
      waitD,
      mWaitD,
      Mux(iCacheOn.B && io.maint.bits.invalidateI, mWaitI, mDone),
    )
  }

  private val dcacheIdle      = WireDefault(true.B)
  private val dcacheFlushDone = WireDefault(true.B)
  private val icacheIdle      = WireDefault(true.B)
  private val iFlushReady     = WireDefault(false.B)
  private val iFlushAccept    = WireDefault(false.B)
  private val uPending        = WireDefault(false.B)
  io.ifetchFlushReady :=
    iCacheOn.B && iFlushReady && !maintBlock && !ufetch.io.busy && !uPending
  iFlushAccept := io.ifetchFlush && io.ifetchFlushReady
  private val ptwWriteFire =
    io.ptw.req.valid && io.ptw.req.ready && io.ptw.req.bits.write
  dcache.foreach { c =>
    c.io.invalidate.valid   := ptwWriteFire
    c.io.invalidate.bits    := io.ptw.req.bits.addr
    c.io.flushReq           := mState === mFlushD
    dcacheIdle              := c.io.idle
    dcacheFlushDone         := c.io.flushDone
    c.io.prefetch.valid     := false.B
    c.io.prefetch.bits.addr := 0.U
  }
  icache.foreach { c =>
    c.io.invalidate         := mState === mInvalidateI
    c.io.flush              := iFlushAccept
    iFlushReady             := c.io.flushReady
    icacheIdle              := c.io.idle
    c.io.prefetch.valid     := false.B
    c.io.prefetch.bits.addr := 0.U
  }

  // Cache-facing wires default to an idle, permanently-empty endpoint when the
  // corresponding cache is absent.
  private val icReqReady  = WireDefault(false.B)
  private val icRespValid = WireDefault(false.B)
  private val icRespBits  = WireDefault(0.U.asTypeOf(new FetchResp))
  private val icRespReady = WireDefault(false.B)
  private val dcReqReady  = WireDefault(false.B)
  private val dcRespValid = WireDefault(false.B)
  private val dcRespBits  = WireDefault(0.U.asTypeOf(new DataResp))
  private val dcRespReady = WireDefault(false.B)

  private val iOutstanding = Wire(UInt(4.W))
  private val dOutstanding = Wire(UInt(4.W))
  iOutstanding := 0.U
  dOutstanding := 0.U

  // Instruction path routing.
  private val iSlowActive = WireDefault(ufetch.io.busy)
  private val iSlowCanRun = !maintBlock && !ufetch.io.busy && !uPending &&
    iOutstanding === 0.U && icacheIdle

  private val icReqValid = io.imem.req.valid && iCacheable &&
    !maintBlock && !iSlowActive
  icache.foreach { c =>
    c.io.imem.req.valid  := icReqValid
    c.io.imem.req.bits   := io.imem.req.bits
    c.io.imem.resp.ready := icRespReady
    icReqReady           := c.io.imem.req.ready
    icRespValid          := c.io.imem.resp.valid
    icRespBits           := c.io.imem.resp.bits
  }

  if (iCacheOn) {
    // Registered uncached-fetch request breaks the long combinational path
    // from the core's redirect target through PMA decode into ufetch.
    val uReqValid  = RegInit(false.B)
    val uReqBits   = RegInit(0.U.asTypeOf(new FetchReq))
    val uReqFault  = RegInit(false.B)
    val uCanAccept = !maintBlock && !ufetch.io.busy && !uReqValid &&
      iOutstanding === 0.U && icacheIdle
    when(uCanAccept) {
      uReqValid := io.imem.req.valid && !iCacheable
      uReqBits  := io.imem.req.bits
      uReqFault := !iAllowed
    }
    uPending            := uReqValid
    iSlowActive         := ufetch.io.busy || uReqValid
    ufetch.io.req.valid := uReqValid && !ufetch.io.busy &&
      iOutstanding === 0.U && icacheIdle
    ufetch.io.req.bits := uReqBits
    ufetch.io.reqFault := uReqFault
    when(ufetch.io.req.valid && ufetch.io.req.ready) {
      uReqValid := false.B
    }
    io.imem.req.ready := Mux(
      iCacheable,
      icReqReady && !maintBlock && !iSlowActive,
      uCanAccept,
    )
  } else {
    iSlowActive         := ufetch.io.busy
    ufetch.io.req.valid := io.imem.req.valid && !iCacheable && iSlowCanRun
    ufetch.io.req.bits  := io.imem.req.bits
    ufetch.io.reqFault  := !iAllowed
    io.imem.req.ready   := Mux(
      iCacheable,
      icReqReady && !maintBlock && !iSlowActive,
      ufetch.io.req.ready && iSlowCanRun,
    )
  }

  private val iCacheReqFire  = icReqValid && icReqReady
  private val iCacheRespFire = icRespValid && icRespReady
  if (iCacheOn) {
    val iOutstandingReg = RegInit(0.U(4.W))
    when(iFlushAccept) {
      // A cache flush discards every in-flight response; only a request
      // accepted in the redirect cycle remains outstanding.
      iOutstandingReg := iCacheReqFire.asUInt
    }.elsewhen(iCacheReqFire || iCacheRespFire) {
      iOutstandingReg :=
        iOutstandingReg + iCacheReqFire.asUInt - iCacheRespFire.asUInt
    }
    iOutstanding := iOutstandingReg
  }

  io.imem.resp.valid   := Mux(iSlowActive, ufetch.io.resp.valid, icRespValid)
  io.imem.resp.bits    := Mux(iSlowActive, ufetch.io.resp.bits, icRespBits)
  icRespReady          := !iSlowActive && io.imem.resp.ready
  ufetch.io.resp.ready := iSlowActive && io.imem.resp.ready

  // Data path routing.
  private val dSlowActive = udata.io.busy
  private val dSlowCanRun = !maintBlock && !udata.io.busy &&
    dOutstanding === 0.U && dcacheIdle

  private val dcReqValid = io.dmem.req.valid && dCacheable &&
    !maintBlock && !dSlowActive
  dcache.foreach { c =>
    c.io.dmem.req.valid  := dcReqValid
    c.io.dmem.req.bits   := io.dmem.req.bits
    c.io.dmem.resp.ready := dcRespReady
    dcReqReady           := c.io.dmem.req.ready
    dcRespValid          := c.io.dmem.resp.valid
    dcRespBits           := c.io.dmem.resp.bits
  }

  udata.io.req.valid := io.dmem.req.valid && !dCacheable && dSlowCanRun
  udata.io.req.bits  := io.dmem.req.bits
  udata.io.reqFault  := !dAllowed

  io.dmem.req.ready := Mux(
    dCacheable,
    dcReqReady && !maintBlock && !dSlowActive,
    udata.io.req.ready && dSlowCanRun,
  )

  private val dCacheReqFire  = dcReqValid && dcReqReady
  private val dCacheRespFire = dcRespValid && dcRespReady
  if (dCacheOn) {
    val dOutstandingReg = RegInit(0.U(4.W))
    when(dCacheReqFire || dCacheRespFire) {
      dOutstandingReg :=
        dOutstandingReg + dCacheReqFire.asUInt - dCacheRespFire.asUInt
    }
    dOutstanding := dOutstandingReg
  }

  io.dmem.resp.valid  := Mux(dSlowActive, udata.io.resp.valid, dcRespValid)
  io.dmem.resp.bits   := Mux(dSlowActive, udata.io.resp.bits, dcRespBits)
  dcRespReady         := !dSlowActive && io.dmem.resp.ready
  udata.io.resp.ready := dSlowActive && io.dmem.resp.ready

  // Page-table walker physical read port (uncached, separate BIU client).
  ptwData.io.req.valid  := io.ptw.req.valid
  ptwData.io.req.bits   := io.ptw.req.bits
  ptwData.io.reqFault   := !pma.io.pAllowed
  io.ptw.req.ready      := ptwData.io.req.ready
  io.ptw.resp.valid     := ptwData.io.resp.valid
  io.ptw.resp.bits      := ptwData.io.resp.bits
  ptwData.io.resp.ready := io.ptw.resp.ready

  if (iCacheOn) {
    io.iStats := icache.get.io.stats
  } else {
    io.iStats.hit  := false.B
    io.iStats.miss := false.B
  }
  if (dCacheOn) {
    io.dStats := dcache.get.io.stats
  } else {
    io.dStats.hit  := false.B
    io.dStats.miss := false.B
  }

  // Maintenance sequencing. Disabled caches skip their drain/flush phases.
  switch(mState) {
    is(mIdle) {}
    is(mWaitD) {
      when(dcacheIdle && !udata.io.busy && dOutstanding === 0.U) {
        mState := Mux(
          mFlushFlag,
          mFlushD,
          Mux(mInvFlag, mWaitI, mDone),
        )
      }
    }
    is(mFlushD) {
      when(dcacheFlushDone) {
        mState := Mux(mInvFlag, mWaitI, mDone)
      }
    }
    is(mWaitI) {
      when(icacheIdle && !ufetch.io.busy && !uPending &&
        iOutstanding === 0.U) {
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
