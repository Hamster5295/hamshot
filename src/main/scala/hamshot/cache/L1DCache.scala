package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.DataReq
import hamshot.DataResp
import hamshot.HamshotParameters
import hamshot.biu.BiuClient
import hamshot.biu.BiuUtils
import hamshot.biu.BiuWriteData
import hamshot.utils.CoreUtils.mergeBytes

class L1DCacheIO(implicit p: HamshotParameters[_]) extends Bundle {
  val dmem       = Flipped(new DataPort)
  val biu        = new BiuClient
  val prefetch   = Flipped(Decoupled(new CachePrefetchReq))
  val flushReq   = Input(Bool())
  val invalidate = Input(Valid(UInt(32.W)))
  val snoop      = Flipped(Decoupled(new CacheSnoopReq))
  val flushDone  = Output(Bool())
  val idle       = Output(Bool())
  val stats      = Output(new CacheStats)
}

/**
  * BRAM-based write-back/write-through L1 data cache.
  *
  * The incoming request is looked up combinationally in the tag/distributed
  * directory in its request cycle; hit/way/victim are registered together
  * with the synchronous data-RAM read address. The response is then available
  * one cycle after acceptance with a registered hit decision. Demand hits can
  * still be accepted every cycle. Mutating misses, dirty writebacks and
  * write-through/no-allocate stores run in one blocking state machine.
  *
  * `flushReq` scans the tags, writes back dirty lines and returns a one-cycle
  * `flushDone` pulse. The prefetch port shares lookup/refill and is reserved
  * for a future prefetcher.
  */
class L1DCache(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new L1DCacheIO)

  // Parameters & Geometry

  private val c              = p.L1Cache.D
  private val sets           = c.Sets
  private val ways           = c.Ways
  private val tagBits        = c.TagBits
  private val lineWords      = c.LineWords
  private val offW           = c.OffsetWidth
  private val idxW           = c.SetWidth
  private val wayW           = c.WayWidth
  private val wordW          = log2Ceil(lineWords)
  private val writeThrough   = c.WriteThrough
  private val writeAllocate  = c.WriteAllocate
  private val writeThroughB  = writeThrough.B
  private val writeAllocateB = writeAllocate.B

  // Storage & Initialization

  // Tags and per-line flags live in distributed async-read RAMs instead of
  // wide register arrays. Valid and dirty are split into separate one-bit
  // arrays so store-hit dirty updates and coherence invalidations use
  // independent write ports and never need to stall the common hit path.
  private val tagStorage =
    Module(new CacheTagArray(sets, ways, tagBits, withDirty = true))
  private val dataStorage =
    Module(new CacheDataArray(sets * ways * lineWords, 32))
  private val initDone = RegInit(false.B)
  private val initSet  = RegInit(0.U(idxW.W))
  private val rr       = RegInit(
    VecInit(Seq.fill(sets)(0.U(wayW.W))),
  )

  // Response Queue

  // Small fall-through response queue. Keeping the head data/valid logic
  // explicit avoids the generic Queue pointer-compare chain on the load
  // completion wakeup path.
  private val respEntries = Reg(Vec(4, new DataResp))
  private val respHead    = RegInit(0.U(2.W))
  private val respTail    = RegInit(0.U(2.W))
  private val respCount   = RegInit(0.U(3.W))
  private val respEnq     = Wire(Decoupled(new DataResp))
  private val respDeq     = Wire(Decoupled(new DataResp))
  respDeq.valid := respCount =/= 0.U || respEnq.valid
  respDeq.bits  := Mux(respCount =/= 0.U, respEntries(respHead), respEnq.bits)
  respEnq.ready := respCount =/= 4.U || respDeq.ready
  when(respEnq.fire && respDeq.fire) {
    when(respCount =/= 0.U) {
      respEntries(respTail) := respEnq.bits
      respTail              := respTail + 1.U
      respHead              := respHead + 1.U
    }
  }.elsewhen(respEnq.fire) {
    respEntries(respTail) := respEnq.bits
    respTail              := respTail + 1.U
    respCount             := respCount + 1.U
  }.elsewhen(respDeq.fire) {
    respHead  := respHead + 1.U
    respCount := respCount - 1.U
  }

  // Pipeline Registers

  private val s0Valid    = RegInit(false.B)
  private val s0Prefetch = RegInit(false.B)
  private val s0Req      = RegInit(0.U.asTypeOf(new DataReq))

  private val s1Valid       = RegInit(false.B)
  private val s1Fresh       = RegInit(false.B)
  private val s1Prefetch    = RegInit(false.B)
  private val s1Req         = RegInit(0.U.asTypeOf(new DataReq))
  private val s1Hit         = RegInit(false.B)
  private val s1Way         = RegInit(0.U(wayW.W))
  private val s1Set         = RegInit(0.U(idxW.W))
  private val s1Tag         = RegInit(0.U(tagBits.W))
  private val s1Word        = RegInit(0.U(wordW.W))
  private val s1Victim      = RegInit(0.U(wayW.W))
  private val s1VictimTag   = RegInit(0.U(tagBits.W))
  private val s1VictimValid = RegInit(false.B)
  private val s1VictimDirty = RegInit(false.B)

  private val geo = new CacheGeometry(offW, idxW, wordW, ways, lineWords)

  private val lastWriteValid = RegInit(false.B)
  private val lastWriteAddr  = RegInit(0.U(32.W))
  private val lastWriteData  = RegInit(0.U(32.W))

  // Operation State

  // Unified operation FSM.
  private val sIdle        = 0.U(4.W)
  private val sWbReq       = 1.U(4.W)
  private val sWbSend      = 2.U(4.W)
  private val sWbResp      = 3.U(4.W)
  private val sFillReq     = 4.U(4.W)
  private val sFillRecv    = 5.U(4.W)
  private val sBypassReq   = 6.U(4.W)
  private val sBypassData  = 7.U(4.W)
  private val sBypassResp  = 8.U(4.W)
  private val sFlushRead   = 9.U(4.W)
  private val sFlushCheck  = 10.U(4.W)
  private val sAtomicReq   = 11.U(4.W)
  private val sAtomicResp  = 12.U(4.W)
  private val sAtomicClean = 13.U(4.W)

  private val opState  = RegInit(sIdle)
  private val opActive = opState =/= sIdle
  // All operation responses (refill, uncached bypass, atomic) are captured
  // into one registered pending response before the flow-through queue. This
  // removes the operation FSM state from the completion wakeup path.
  private val opRespValid = RegInit(false.B)
  private val opRespBits  = RegInit(0.U.asTypeOf(new DataResp))
  private val opRespFire  = opRespValid && respEnq.ready
  private val opPrefetch  = RegInit(false.B)
  private val opNeedResp  = RegInit(false.B)
  private val opIsStore   = RegInit(false.B)
  private val opFlush     = RegInit(false.B)
  private val opWT        = RegInit(false.B)
  private val opAddr      = RegInit(0.U(32.W))
  private val opWdata     = RegInit(0.U(32.W))
  private val opWstrb     = RegInit(0.U(4.W))
  private val opMerged    = RegInit(0.U(32.W))
  private val opSet       = RegInit(0.U(idxW.W))
  private val opTag       = RegInit(0.U(tagBits.W))
  private val opWord      = RegInit(0.U(wordW.W))
  private val opVictim    = RegInit(0.U(wayW.W))
  private val opVictimTag = RegInit(0.U(tagBits.W))
  private val opBeatIdx   = RegInit(0.U(wordW.W))
  private val opWbIdx     = RegInit(0.U(wordW.W))
  private val opFillFault = RegInit(false.B)
  private val opCapData   = RegInit(0.U(32.W))
  private val opAtomicOp  = RegInit(0.U(4.W))
  private val opAtomicSrc = RegInit(0.U(32.W))
  private val opAfterWb   = RegInit(false.B)
  private val wbDataReady = RegInit(false.B)

  // L0 Data Buffer

  // Small direct-mapped word buffer. Hits are looked up on the incoming
  // request and registered so the response arrives one cycle earlier than the
  // BRAM hit path without putting the L0 tag compare on the wakeup cone.
  private val l0Entries     = 128
  private val l0IdxW        = log2Ceil(l0Entries)
  private val l0TagW        = 32 - 2 - l0IdxW
  private val l0EpochW      = 32
  private val l0Epoch       = RegInit(1.U(l0EpochW.W))
  private val l0Tag         = Mem(l0Entries, UInt((l0EpochW + l0TagW).W))
  private val l0Data        = Mem(l0Entries, UInt(32.W))
  private val l0AcceptReadQ = RegInit(false.B)
  private val l0HitQ        = RegInit(false.B)
  private val l0DataQ       = Reg(UInt(32.W))
  private def l0IdxOf(addr: UInt): UInt = addr(l0IdxW + 1, 2)
  private def l0TagOf(addr: UInt): UInt = addr(31, l0IdxW + 2)
  private val l0RespValidQ = l0AcceptReadQ && l0HitQ
  private val l0RespFire =
    l0RespValidQ && !opRespValid && respEnq.ready
  private val l0SlotFree = !l0RespValidQ || l0RespFire

  // Write-Through Queue State

  // Small write-through store queue. Coherent write-through hits update the
  // L1 data array and respond immediately while the queued write drains to the
  // shared L2; misses, atomics and flushes wait until the queue is empty.
  private val wtDepth    = 8
  private val wtIdxW     = log2Ceil(wtDepth)
  private val wtCntW     = log2Ceil(wtDepth + 1)
  private val wtAddrQ    = RegInit(VecInit(Seq.fill(wtDepth)(0.U(32.W))))
  private val wtDataQ    = RegInit(VecInit(Seq.fill(wtDepth)(0.U(32.W))))
  private val wtStrbQ    = RegInit(VecInit(Seq.fill(wtDepth)(0.U(4.W))))
  private val wtHead     = RegInit(0.U(wtIdxW.W))
  private val wtTail     = RegInit(0.U(wtIdxW.W))
  private val wtCount    = RegInit(0.U(wtCntW.W))
  private val sDrainIdle = 0.U(2.W)
  private val sDrainReq  = 1.U(2.W)
  private val sDrainSend = 2.U(2.W)
  private val sDrainResp = 3.U(2.W)
  private val dState     = RegInit(sDrainIdle)
  private val dAddr      = RegInit(0.U(32.W))
  private val dData      = RegInit(0.U(32.W))
  private val dStrb      = RegInit(0.U(4.W))
  private val wtEmpty    = wtCount === 0.U

  // Flush State

  private val flushServed  = RegInit(false.B)
  private val flushDoneReg = RegInit(false.B)
  private val flushWay     = RegInit(0.U(wayW.W))
  private val flushSet     = RegInit(0.U(idxW.W))
  flushDoneReg := false.B

  // Request Input & Lookup

  // Incoming request selected for capture into the input register stage.
  private val inputReq = Wire(new DataReq)
  inputReq.write := Mux(
    io.dmem.req.valid,
    io.dmem.req.bits.write,
    false.B,
  )
  inputReq.addr := Mux(
    io.dmem.req.valid,
    io.dmem.req.bits.addr,
    io.prefetch.bits.addr,
  )
  inputReq.wdata     := Mux(io.dmem.req.valid, io.dmem.req.bits.wdata, 0.U)
  inputReq.wstrb     := Mux(io.dmem.req.valid, io.dmem.req.bits.wstrb, 0.U)
  inputReq.atomic    := io.dmem.req.valid && io.dmem.req.bits.atomic
  inputReq.atomicOp  := io.dmem.req.bits.atomicOp
  inputReq.atomicSrc := io.dmem.req.bits.atomicSrc

  // Incoming L0 lookup for demand reads. Use the raw request address so the
  // PMA/cacheable valid mux is not on the L0 tag-address path.
  private val l0InAddr  = io.dmem.req.bits.addr
  private val l0InIdx   = l0IdxOf(l0InAddr)
  private val l0InRaw   = l0Tag.read(l0InIdx)
  private val l0InTag   = l0InRaw(l0EpochW + l0TagW - 1, l0EpochW)
  private val l0InEpoch = l0InRaw(l0EpochW - 1, 0)
  private val l0InData  = l0Data.read(l0InIdx)
  private val l0InMatch = l0InEpoch === l0Epoch &&
    l0InTag === l0TagOf(l0InAddr)

  // Combinational lookup for the registered input request.
  private val candSet  = geo.setOf(s0Req.addr)
  private val candTag  = geo.tagOf(s0Req.addr)
  private val candWord = geo.wordOf(s0Req.addr)

  // Tag directory read: candidate lookup or flush scan.
  private val flushTagRead = opState === sFlushRead ||
    opState === sFlushCheck
  private val tagRdSet = Mux(flushTagRead, flushSet, candSet)
  tagStorage.io.mainReadSet := tagRdSet
  private val tagLookup      = tagStorage.io.mainTags
  private val validLookup    = tagStorage.io.mainVals
  private val dirtyLookup    = tagStorage.io.mainDirts
  private val atomicInvValid = opState === sAtomicReq && io.biu.req.fire
  private val invValid       = io.invalidate.valid || atomicInvValid
  private val invAddr  = Mux(io.invalidate.valid, io.invalidate.bits, opAddr)
  private val snoopSet = geo.setOf(io.snoop.bits.addr)
  private val snoopTag = geo.tagOf(io.snoop.bits.addr)
  tagStorage.io.snoopReadSet := snoopSet
  private val snoopTags   = tagStorage.io.snoopTags
  private val snoopValids = tagStorage.io.snoopVals

  private val candWayHit =
    VecInit((0 until ways).map(w => validLookup(w) && tagLookup(w) === candTag))
  private val candHit        = candWayHit.asUInt.orR
  private val candWay        = PriorityEncoder(candWayHit.asUInt)
  private val candInvalidWay = VecInit((0 until ways).map(w => !validLookup(w)))
  private val candVictim     = Mux(
    candInvalidWay.asUInt.orR,
    PriorityEncoder(candInvalidWay.asUInt),
    rr(candSet),
  )
  private val candVictimValid = validLookup(candVictim)
  private val candVictimDirty = dirtyLookup(candVictim)
  private val candVictimTag   = tagLookup(candVictim)

  private val candDataAddr = geo.dataAddr(candSet, candWay, candWord)
  private val s1DataAddr   = geo.dataAddr(s1Set, s1Way, s1Word)

  // Atomic Request

  // Atomic requests use the same registered s0 lookup as normal requests;
  // only the decision to start the bypass/writeback FSM waits for registered
  // tag state. This keeps the incoming dmem address off the cache FSM.
  private val atomicIn     = s0Valid && s0Req.atomic
  private val atomHit      = candHit
  private val atomWay      = candWay
  private val atomWayDirty = candHit && dirtyLookup(atomWay)

  private val dataRead   = Wire(UInt(32.W))
  private val hitRawData = dataRead
  private val hitData    = Mux(
    lastWriteValid && s1Req.addr === lastWriteAddr,
    lastWriteData,
    hitRawData,
  )
  private val wtPop          = dState === sDrainResp && io.biu.resp.fire
  private val wtQueueCanPush = wtCount =/= wtDepth.U || wtPop
  private val wtStoreHit     = s1Valid && s1Hit && s1Req.write &&
    writeThroughB && !s1Prefetch
  private val wtStoreReady = !wtStoreHit || wtQueueCanPush
  private val wtMissStore  = s1Valid && !s1Hit && s1Req.write &&
    writeThroughB && !s1Prefetch && !opActive && !opRespValid
  private val wtMissRespValid = wtMissStore && wtQueueCanPush
  private val wtMissDone      = wtMissRespValid && respEnq.ready

  private val simpleHit    = s1Valid && s1Hit && wtStoreReady && !opRespValid
  private val stageHitDone = simpleHit && (s1Prefetch || respEnq.ready)
  private val stageHold    = s1Valid && s1Hit && !stageHitDone
  // A single-port SRAM cannot perform a store-hit write and a new s0 lookup
  // read in the same cycle. Give the write priority and retry the advance.
  private val storeHitFire = simpleHit && s1Req.write &&
    !s1Prefetch && respEnq.ready
  private val s1MissStart = s1Valid && !s1Hit && !opActive &&
    wtEmpty && !wtMissStore
  private val s1CanTake     = !s1Valid || stageHitDone || wtMissDone
  private val s0AtomicStart = atomicIn && !opActive && !s1Valid &&
    wtEmpty && !io.flushReq
  // An accepted request still enters s0, then its duplicate pipeline entry is
  // dropped when the registered L0 response is presented a cycle later.
  private val s0Kill            = s0Valid && l0RespValidQ
  private val sramStoreConflict =
    if (p.UseSram) storeHitFire else false.B
  private val s0Advance = s0Valid && !s0Req.atomic && !opActive &&
    !s1MissStart && s1CanTake && !s0Kill && !sramStoreConflict
  private val canAccept =
    initDone && l0SlotFree &&
      (!s0Valid || s0Advance || s0Kill) && !opActive && !opRespValid &&
      !io.flushReq

  io.dmem.req.ready := canAccept
  io.prefetch.ready := canAccept && !io.dmem.req.valid

  private val acceptDemand   = io.dmem.req.fire
  private val acceptPrefetch =
    !io.dmem.req.valid && io.prefetch.valid && canAccept
  private val l0AcceptReadRaw =
    acceptDemand && !io.dmem.req.bits.write && !io.dmem.req.bits.atomic &&
      (!s0Valid || s0Kill) && !s1Valid &&
      !io.invalidate.valid && !io.snoop.fire
  private val s0Load             = acceptDemand || acceptPrefetch
  private val acceptPrefetchFlag = !acceptDemand && acceptPrefetch

  // Data Array Read Port

  // Data RAM read port: candidate lookup, held stage, or writeback data.
  private val wbLast       = opWbIdx === (lineWords - 1).U
  private val wbIssueFirst = opState === sWbReq && io.biu.req.fire
  private val wbIssueNext  = opState === sWbSend &&
    io.biu.wdata.fire && !wbLast
  private val wbReadEn  = wbIssueFirst || wbIssueNext
  private val wbReadIdx = Mux(
    opState === sWbReq,
    0.U(wordW.W),
    (opWbIdx + 1.U)(wordW - 1, 0),
  )
  private val wbHold     = opState === sWbSend && wbDataReady && !wbIssueNext
  private val dataRdEn   = s0Advance || wbReadEn || wbHold || stageHold
  private val dataRdAddr = Mux(
    wbReadEn,
    geo.dataAddr(opSet, opVictim, wbReadIdx),
    Mux(
      wbHold,
      geo.dataAddr(opSet, opVictim, opWbIdx),
      Mux(s0Advance, candDataAddr, s1DataAddr),
    ),
  )
  dataStorage.io.rdAddr := dataRdAddr
  dataStorage.io.rdEn   := dataRdEn
  dataRead              := dataStorage.io.rdData
  private val wbData = dataRead

  // Response Routing

  // Response sources.
  private val hitRespValid   = simpleHit && !s1Prefetch
  private val fillLast       = opBeatIdx === (lineWords - 1).U
  private val fillFinalFault = opFillFault || io.biu.resp.bits.fault

  respEnq.valid := hitRespValid || l0RespValidQ || opRespValid ||
    wtMissRespValid
  when(opRespValid) {
    respEnq.bits := opRespBits
  }.elsewhen(l0RespValidQ) {
    respEnq.bits.rdata     := l0DataQ
    respEnq.bits.fault     := false.B
    respEnq.bits.pageFault := false.B
  }.elsewhen(hitRespValid) {
    respEnq.bits.rdata     := Mux(s1Req.write, 0.U, hitData)
    respEnq.bits.fault     := false.B
    respEnq.bits.pageFault := false.B
  }.elsewhen(wtMissRespValid) {
    respEnq.bits.rdata     := 0.U
    respEnq.bits.fault     := false.B
    respEnq.bits.pageFault := false.B
  }.otherwise {
    respEnq.bits := 0.U.asTypeOf(new DataResp)
  }
  when(opRespFire) {
    opRespValid := false.B
  }

  io.dmem.resp.valid := respDeq.valid
  io.dmem.resp.bits  := respDeq.bits
  respDeq.ready      := io.dmem.resp.ready

  io.stats.hit := (s1Valid && s1Fresh && !s1Prefetch && s1Hit) ||
    l0RespValidQ
  io.stats.miss := s1Valid && s1Fresh && !s1Prefetch && !s1Hit

  // BIU Request

  // BIU request mux.
  BiuUtils.tieIdle(io.biu)
  when(opState === sWbReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := true.B
    io.biu.req.bits.addr  := Cat(opVictimTag, opSet, 0.U(offW.W))
    io.biu.req.bits.len   := (lineWords - 1).U(4.W)
  }.elsewhen(opState === sFillReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := false.B
    io.biu.req.bits.addr  := Cat(opTag, opSet, 0.U(offW.W))
    io.biu.req.bits.len   := (lineWords - 1).U(4.W)
  }.elsewhen(opState === sBypassReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := true.B
    io.biu.req.bits.addr  := opAddr
    io.biu.req.bits.len   := 0.U
  }.elsewhen(opState === sAtomicReq) {
    io.biu.req.valid          := true.B
    io.biu.req.bits.write     := false.B
    io.biu.req.bits.addr      := opAddr
    io.biu.req.bits.len       := 0.U
    io.biu.req.bits.atomic    := true.B
    io.biu.req.bits.atomicOp  := opAtomicOp
    io.biu.req.bits.atomicSrc := opAtomicSrc
  }.elsewhen(dState === sDrainReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := true.B
    io.biu.req.bits.addr  := dAddr
    io.biu.req.bits.len   := 0.U
  }

  // BIU Write Data

  // BIU write-data mux.
  when(opState === sWbSend && wbDataReady) {
    io.biu.wdata.valid     := true.B
    io.biu.wdata.bits.data := wbData
    io.biu.wdata.bits.strb := "b1111".U
    io.biu.wdata.bits.last := wbLast
  }.elsewhen(opState === sBypassData) {
    io.biu.wdata.valid     := true.B
    io.biu.wdata.bits.data := opWdata
    io.biu.wdata.bits.strb := opWstrb
    io.biu.wdata.bits.last := true.B
  }.elsewhen(dState === sDrainSend) {
    io.biu.wdata.valid     := true.B
    io.biu.wdata.bits.data := dData
    io.biu.wdata.bits.strb := dStrb
    io.biu.wdata.bits.last := true.B
  }

  // BIU Response

  // BIU response ready.
  when(opState === sWbResp) {
    io.biu.resp.ready := true.B
  }.elsewhen(opState === sBypassResp) {
    io.biu.resp.ready := opNeedResp && !opRespValid
  }.elsewhen(opState === sFillRecv) {
    io.biu.resp.ready := true.B
  }.elsewhen(opState === sAtomicResp) {
    io.biu.resp.ready := !opRespValid
  }.elsewhen(dState === sDrainResp) {
    io.biu.resp.ready := true.B
  }

  // Atomic Request Start

  // Atomic bypass request: make older copies coherent, then issue directly to
  // the BIU without cache allocation. All tag state comes from the registered
  // s0 lookup so the request address never drives the cache FSM in one cycle.
  when(s0AtomicStart) {
    opAddr      := s0Req.addr
    opAtomicOp  := s0Req.atomicOp
    opAtomicSrc := s0Req.atomicSrc
    opNeedResp  := true.B
    opPrefetch  := false.B
    opIsStore   := false.B
    opFlush     := false.B
    opWT        := false.B
    when(atomWayDirty) {
      opVictim    := atomWay
      opSet       := candSet
      opVictimTag := tagLookup(atomWay)
      opWbIdx     := 0.U
      wbDataReady := false.B
      opAfterWb   := true.B
      opState     := sWbReq
    }.otherwise {
      opVictim := atomWay
      opSet    := candSet
      opState  := Mux(atomHit, sAtomicClean, sAtomicReq)
    }
  }

  // Input & Lookup Stages

  // Input register stage.
  when(canAccept) {
    s0Prefetch := acceptPrefetchFlag
    s0Req      := inputReq
  }
  when(s0Load) {
    s0Valid := true.B
  }.elsewhen(s0Advance || s0AtomicStart || s0Kill) {
    s0Valid := false.B
  }
  when(l0SlotFree) {
    l0AcceptReadQ := l0AcceptReadRaw
    l0HitQ        := l0InMatch
    l0DataQ       := l0InData
  }

  // Lookup-result stage handling.
  when(s0Advance) {
    s1Valid       := true.B
    s1Fresh       := true.B
    s1Prefetch    := s0Prefetch
    s1Req         := s0Req
    s1Hit         := candHit
    s1Way         := candWay
    s1Set         := candSet
    s1Tag         := candTag
    s1Word        := candWord
    s1Victim      := candVictim
    s1VictimTag   := candVictimTag
    s1VictimValid := candVictimValid
    s1VictimDirty := candVictimDirty
  }.otherwise {
    when(s1Valid && s1Fresh) {
      s1Fresh := false.B
    }
    when(stageHitDone || wtMissDone || s1MissStart) {
      s1Valid := false.B
    }
  }

  // Hit Side Effects & Replacement

  // Hit side effects and replacement state.
  private val wtPush      = (storeHitFire && writeThroughB) || wtMissDone
  private val storeMerged = mergeBytes(hitData, s1Req.wdata, s1Req.wstrb)

  // Data Array Write Port

  // Single data-RAM write port shared by store hits, refill beats and
  // write-through hit updates.
  private val fillWriteEn = opState === sFillRecv && io.biu.resp.fire
  private val wtWriteEn   = opState === sBypassResp && io.biu.resp.fire &&
    !io.biu.resp.bits.fault && opWT
  private val dataWrEn      = storeHitFire || fillWriteEn || wtWriteEn
  private val fillWriteData = Mux(
    opIsStore && opBeatIdx === opWord,
    mergeBytes(io.biu.resp.bits.data, opWdata, opWstrb),
    io.biu.resp.bits.data,
  )
  private val dataWrAddr = Mux(
    storeHitFire,
    s1DataAddr,
    Mux(
      fillWriteEn,
      geo.dataAddr(opSet, opVictim, opBeatIdx),
      geo.dataAddr(opSet, opVictim, opWord),
    ),
  )
  private val dataWrData = Mux(
    storeHitFire,
    storeMerged,
    Mux(fillWriteEn, fillWriteData, opMerged),
  )
  dataStorage.io.wrEn   := dataWrEn
  dataStorage.io.wrAddr := dataWrAddr
  dataStorage.io.wrData := dataWrData
  if (p.Sim && p.UseSram) {
    assert(
      !(dataRdEn && dataWrEn),
      "L1D data array single-port read/write conflict",
    )
  }

  when(s1Valid && s1Hit && !s1Prefetch) {
    rr(s1Set) := (s1Way + 1.U)(wayW - 1, 0)
  }
  lastWriteValid := storeHitFire
  when(storeHitFire) {
    lastWriteAddr := s1Req.addr
    lastWriteData := storeMerged
  }

  // Write-Through Queue Update

  // Write-through store queue push/pop and drain state machine.
  when(wtPush) {
    wtAddrQ(wtTail) := s1Req.addr
    wtDataQ(wtTail) := s1Req.wdata
    wtStrbQ(wtTail) := s1Req.wstrb
    wtTail          := wtTail + 1.U
  }
  when(wtPop) {
    wtHead := wtHead + 1.U
  }
  when(wtPush && !wtPop) {
    wtCount := wtCount + 1.U
  }.elsewhen(!wtPush && wtPop) {
    wtCount := wtCount - 1.U
  }
  when(dState === sDrainIdle && wtCount =/= 0.U && opState === sIdle) {
    dAddr  := wtAddrQ(wtHead)
    dData  := wtDataQ(wtHead)
    dStrb  := wtStrbQ(wtHead)
    dState := sDrainReq
  }
  when(dState === sDrainReq && io.biu.req.fire) {
    dState := sDrainSend
  }
  when(dState === sDrainSend && io.biu.wdata.fire) {
    dState := sDrainResp
  }
  when(dState === sDrainResp && io.biu.resp.fire) {
    dState := sDrainIdle
  }

  // Operation Start

  // Start a miss or write-through operation when the stage is not a simple hit.
  private val bypassStore = s1Req.write &&
    (writeThroughB || !writeAllocateB)
  private val startMiss = s1MissStart

  when(startMiss) {
    when(bypassStore) {
      opState    := sBypassReq
      opPrefetch := false.B
      opNeedResp := true.B
      opIsStore  := true.B
      opFlush    := false.B
      opWT       := false.B
      opAddr     := s1Req.addr
      opWdata    := s1Req.wdata
      opWstrb    := s1Req.wstrb
      opSet      := s1Set
      opWord     := s1Word
    }.otherwise {
      opPrefetch  := s1Prefetch
      opNeedResp  := !s1Prefetch
      opIsStore   := s1Req.write && !s1Prefetch
      opFlush     := false.B
      opWT        := false.B
      opAddr      := s1Req.addr
      opWdata     := s1Req.wdata
      opWstrb     := s1Req.wstrb
      opSet       := s1Set
      opTag       := s1Tag
      opWord      := s1Word
      opVictim    := s1Victim
      opVictimTag := s1VictimTag
      opBeatIdx   := 0.U
      opFillFault := false.B
      opCapData   := 0.U
      when(s1VictimValid && s1VictimDirty) {
        opState := sWbReq
      }.otherwise {
        opState := sFillReq
      }
    }
  }

  // Writeback

  // Writeback data issue/advance.
  when(wbReadEn) {
    wbDataReady := true.B
  }.elsewhen(opState === sWbSend && io.biu.wdata.fire && wbLast) {
    wbDataReady := false.B
  }
  when(opState === sWbReq && io.biu.req.fire) {
    opWbIdx := 0.U
    opState := sWbSend
  }

  // Main Operation FSM

  // Main operation FSM.
  when(opState === sWbSend && io.biu.wdata.fire) {
    when(wbLast) {
      opState := sWbResp
    }.otherwise {
      opWbIdx := opWbIdx + 1.U
    }
  }

  when(opState === sWbResp && io.biu.resp.fire) {
    when(opAfterWb) {
      opAfterWb := false.B
      opState   := sAtomicReq
    }.elsewhen(opFlush) {
      val lastEntry =
        flushWay === (ways - 1).U && flushSet === (sets - 1).U
      when(lastEntry) {
        opState      := sIdle
        opFlush      := false.B
        flushServed  := true.B
        flushDoneReg := true.B
      }.otherwise {
        flushWay := Mux(
          flushWay === (ways - 1).U,
          0.U(wayW.W),
          (flushWay + 1.U)(wayW - 1, 0),
        )
        when(flushWay === (ways - 1).U) {
          flushSet := (flushSet + 1.U)(idxW - 1, 0)
        }
        opState := sFlushRead
      }
    }.otherwise {
      opState := sFillReq
    }
  }

  when(opState === sFillReq && io.biu.req.fire) {
    opState     := sFillRecv
    opBeatIdx   := 0.U
    opFillFault := false.B
  }

  when(opState === sFillRecv && io.biu.resp.fire) {
    opFillFault := fillFinalFault
    when(opBeatIdx === opWord && !opIsStore) {
      opCapData := io.biu.resp.bits.data
    }
    when(fillLast) {
      when(!fillFinalFault) {
        rr(opSet) := (opVictim + 1.U)(wayW - 1, 0)
      }
      when(opNeedResp) {
        opRespValid      := true.B
        opRespBits.rdata := Mux(
          opIsStore,
          0.U,
          Mux(opWord === opBeatIdx, io.biu.resp.bits.data, opCapData),
        )
        opRespBits.fault     := fillFinalFault
        opRespBits.pageFault := false.B
      }
      opState := sIdle
    }.otherwise {
      opBeatIdx := opBeatIdx + 1.U
    }
  }

  when(opState === sBypassReq && io.biu.req.fire) {
    opState := sBypassData
  }

  when(opState === sBypassData && io.biu.wdata.fire) {
    opState := sBypassResp
  }

  when(opState === sBypassResp && io.biu.resp.fire) {
    when(opNeedResp) {
      opRespValid          := true.B
      opRespBits.rdata     := 0.U
      opRespBits.fault     := io.biu.resp.bits.fault
      opRespBits.pageFault := false.B
    }
    opState := sIdle
  }
  when(opState === sAtomicReq && io.biu.req.fire) {
    opState := sAtomicResp
  }
  when(opState === sAtomicClean) {
    opState := sAtomicReq
  }
  when(opState === sAtomicResp && io.biu.resp.fire) {
    opRespValid          := true.B
    opRespBits.rdata     := io.biu.resp.bits.data
    opRespBits.fault     := io.biu.resp.bits.fault
    opRespBits.pageFault := false.B
    opState              := sIdle
  }

  // Coherence & Invalidation

  // Physical page-table A/D write invalidation and remote coherence
  // invalidation update the tag/valid/dirty word through the arbitrated
  // metadata write port below. Keep the forwarding snapshot coherent too.
  when(invValid &&
    lastWriteValid &&
    lastWriteAddr(31, offW) === invAddr(31, offW)) {
    lastWriteValid := false.B
  }
  when(io.snoop.fire &&
    lastWriteValid &&
    lastWriteAddr(31, offW) === io.snoop.bits.addr(31, offW)) {
    lastWriteValid := false.B
  }

  // Flush Scan

  // Cache flush scan.
  when(!io.flushReq) {
    flushServed := false.B
  }

  val flushStart = initDone && io.flushReq && !opActive && !opRespValid &&
    !flushServed && !s0Valid && !s1Valid && !respDeq.valid && wtEmpty
  when(flushStart) {
    opState      := sFlushRead
    opFlush      := true.B
    flushWay     := 0.U
    flushSet     := 0.U
    flushDoneReg := false.B
  }

  when(opState === sFlushRead) {
    opState := sFlushCheck
  }

  when(opState === sFlushCheck) {
    val entryValid = validLookup(flushWay)
    val entryDirty = dirtyLookup(flushWay)
    when(entryValid && entryDirty) {
      opVictim    := flushWay
      opSet       := flushSet
      opVictimTag := tagLookup(flushWay)
      opWbIdx     := 0.U
      opState     := sWbReq
    }.otherwise {
      val lastEntry =
        flushWay === (ways - 1).U && flushSet === (sets - 1).U
      when(lastEntry) {
        opState      := sIdle
        opFlush      := false.B
        flushServed  := true.B
        flushDoneReg := true.B
      }.otherwise {
        flushWay := Mux(
          flushWay === (ways - 1).U,
          0.U(wayW.W),
          (flushWay + 1.U)(wayW - 1, 0),
        )
        when(flushWay === (ways - 1).U) {
          flushSet := (flushSet + 1.U)(idxW - 1, 0)
        }
        opState := sFlushRead
      }
    }
  }

  // Tag Initialization

  // Clear the tag valid/dirty RAM once after reset before accepting requests.
  when(!initDone) {
    when(initSet === (sets - 1).U) {
      initDone := true.B
      initSet  := 0.U
    }.otherwise {
      initSet := initSet + 1.U
    }
  }

  // Tag Metadata Update

  // Per-array metadata updates. Tag installs happen only on refill completion;
  // valid clears are arbitrated between operations and coherence; dirty updates
  // from store hits use a separate array and can proceed in the same cycle.
  private val initActive     = !initDone
  private val startMissClear = startMiss && !bypassStore
  private val atomCleanClear = opState === sAtomicClean
  private val wbClear        = opState === sWbResp && io.biu.resp.fire &&
    (opAfterWb || opFlush)
  private val fillInstall = opState === sFillRecv && io.biu.resp.fire &&
    fillLast && !fillFinalFault
  private val validOpWrite =
    startMissClear || atomCleanClear || wbClear || fillInstall

  // Pending Invalidate Queue

  // Pending physical page-table / atomic invalidations while a valid write is
  // using the port. Two slots are ample because page-table updates are
  // serialized by the walker.
  private val invPend = RegInit(
    VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(UInt(32.W))))),
  )
  private val invCanTake     = initDone && !validOpWrite
  private val invTakePending = invCanTake && invPend(0).valid
  private val invTakeDirect  = invCanTake && !invPend(0).valid && invValid
  private val invTake        = invTakePending || invTakeDirect
  private val invAddrNow     = Mux(invTakePending, invPend(0).bits, invAddr)
  private val invSetNow      = geo.setOf(invAddrNow)
  private val invTagNow      = geo.tagOf(invAddrNow)
  tagStorage.io.extraReadSet := invSetNow
  private val invTags   = tagStorage.io.extraTags
  private val invValids = tagStorage.io.extraVals
  private val invMatch  = VecInit((0 until ways).map(w =>
    invValids(w) && invTags(w) === invTagNow,
  ))

  io.snoop.ready := initDone && !validOpWrite && !invPend(0).valid &&
    !invValid
  private val snoopFire  = io.snoop.fire
  private val snoopMatch = VecInit((0 until ways).map(w =>
    snoopValids(w) && snoopTags(w) === snoopTag,
  ))

  // Two-entry pending invalidate queue.
  private val invPush       = invValid && !invTakeDirect
  private val postPop0Valid =
    Mux(invTakePending, invPend(1).valid, invPend(0).valid)
  private val postPop0Bits =
    Mux(invTakePending, invPend(1).bits, invPend(0).bits)
  private val postPop1Valid = Mux(invTakePending, false.B, invPend(1).valid)
  private val postPop1Bits  = Mux(invTakePending, 0.U, invPend(1).bits)
  if (p.Sim) assert(!(invPush && postPop0Valid && postPop1Valid))
  invPend(0).valid := postPop0Valid || invPush
  invPend(0).bits  := Mux(postPop0Valid, postPop0Bits, invAddr)
  invPend(1).valid := postPop1Valid || (invPush && postPop0Valid)
  invPend(1).bits  := Mux(postPop1Valid, postPop1Bits, invAddr)

  tagStorage.io.tagWrEn   := fillInstall
  tagStorage.io.tagWrSet  := opSet
  tagStorage.io.tagWrWay  := opVictim
  tagStorage.io.tagWrData := opTag

  for (w <- 0 until ways) {
    val opWrWay =
      (startMissClear && s1Victim === w.U) ||
        (atomCleanClear && opVictim === w.U) ||
        ((wbClear || fillInstall) && opVictim === w.U)
    val invWrWay    = invTake && invMatch(w)
    val snoopWrWay  = !invTake && snoopFire && snoopMatch(w)
    val validWrEn   = initActive || opWrWay || invWrWay || snoopWrWay
    val validWrAddr = Mux(
      initActive,
      initSet,
      Mux(
        startMissClear,
        s1Set,
        Mux(
          atomCleanClear || wbClear || fillInstall,
          opSet,
          Mux(invWrWay, invSetNow, snoopSet),
        ),
      ),
    )
    val validWrData =
      !initActive && fillInstall && opVictim === w.U
    tagStorage.io.validWrEn(w)   := validWrEn
    tagStorage.io.validWrAddr(w) := validWrAddr
    tagStorage.io.validWrData(w) := validWrData

    val fillDirty  = fillInstall && opVictim === w.U
    val storeDirty = storeHitFire && !writeThroughB && s1Way === w.U
    tagStorage.io.dirtyWrEn(w)   := fillDirty || storeDirty
    tagStorage.io.dirtyWrAddr(w) := Mux(fillDirty, opSet, s1Set)
    tagStorage.io.dirtyWrData(w) := Mux(fillDirty, opIsStore, true.B)
  }

  // L0 Data Buffer Update

  private val l0Clear = startMissClear || atomCleanClear || wbClear ||
    invValid || snoopFire || flushStart ||
    (fillWriteEn && (opFillFault || io.biu.resp.bits.fault))
  private val hitRespFire = hitRespValid && respEnq.ready
  private val fillL0Addr  = Cat(opTag, opSet, opBeatIdx, 0.U(2.W))
  private val l0HitWrite  = storeHitFire || (hitRespFire && !s1Req.write)
  private val l0WrEn      = l0HitWrite ||
    (fillWriteEn && !opFillFault && !io.biu.resp.bits.fault)
  private val l0WrAddr = Mux(l0HitWrite, s1Req.addr, fillL0Addr)
  private val l0WrData = Mux(
    storeHitFire,
    storeMerged,
    Mux(hitRespFire && !s1Req.write, hitData, fillWriteData),
  )
  when(l0WrEn) {
    val idx = l0IdxOf(l0WrAddr)
    l0Tag.write(idx, Cat(l0TagOf(l0WrAddr), l0Epoch))
    l0Data.write(idx, l0WrData)
  }
  when(l0Clear) {
    l0Epoch := l0Epoch + 1.U
  }

  // Status Outputs

  io.flushDone := flushDoneReg
  io.idle := initDone && !s0Valid && !s1Valid && !opActive && !opRespValid &&
    !l0RespValidQ && !respDeq.valid && wtEmpty
}
