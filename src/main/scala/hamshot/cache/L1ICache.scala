package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.FetchResp
import hamshot.HamshotParameters
import hamshot.biu.BiuClient
import hamshot.biu.BiuUtils
import hamshot.biu.BiuWriteData

class L1ICacheIO(implicit p: HamshotParameters[_]) extends Bundle {
  val imem       = Flipped(new FetchPort)
  val biu        = new BiuClient
  val prefetch   = Flipped(Decoupled(new CachePrefetchReq))
  val invalidate = Input(Bool())
  val snoop      = Flipped(Decoupled(new CacheSnoopReq))
  val flush      = Input(Bool())
  val flushReady = Output(Bool())
  val idle       = Output(Bool())
  val stats      = Output(new CacheStats)
}

/**
  * BRAM-based L1 instruction cache.
  *
  * The tag lookup for an incoming request is performed combinationally in the
  * request cycle and its hit/way result is registered together with the
  * synchronous data-RAM address. The response is therefore available on the
  * next cycle (one-cycle hit) while the tag result is already a register
  * output, keeping the cache response off the tag-compare timing path.
  * Accepted requests may still be issued every cycle. A single blocking miss
 * refill state machine preserves response order.
  *
  * The optional prefetch port shares the lookup/refill path without producing
  * a core response or affecting hit/miss statistics. It is reserved for a
  * future prefetcher.
  */
class L1ICache(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new L1ICacheIO)

  // Parameters & Geometry

  private val c            = p.L1Cache.I
  private val sets         = c.Sets
  private val ways         = c.Ways
  private val tagBits      = c.TagBits
  private val lineWords    = c.LineWords
  private val lineQwords   = c.LineQwords
  private val offW         = c.OffsetWidth
  private val idxW         = c.SetWidth
  private val wayW         = c.WayWidth
  private val pairW        = math.max(1, log2Ceil(lineQwords))
  private val beatW        = log2Ceil(lineWords)
  private val tagSramStall = if (p.UseSram) Wire(Bool()) else false.B
  private val tagSramBusy  = if (p.UseSram) Wire(Bool()) else false.B

  // Storage & Initialization

  // Tags are small asynchronous read NORAMs (distributed RAM) so the incoming
  // address can be compared before the synchronous BRAM data read is issued.
  // The ASIC path maps the packed tag/valid word to a single-port synchronous
  // bit-write SRAM macro and launches the lookup one cycle early.
  private val tagStorage =
    if (!p.UseSram) {
      Some(Module(new CacheTagArray(sets, ways, tagBits, withDirty = false)))
    } else {
      None
    }
  private val tagSram =
    if (p.UseSram) {
      Some(Module(new CacheTagArraySram(sets, ways, tagBits)))
    } else {
      None
    }
  private val dataStorage =
    Module(new CacheDataArray(sets * ways * lineQwords, 64, p.UseSram))
  private val initDone = RegInit(false.B)
  private val initSet  = RegInit(0.U(idxW.W))
  private val invSweep = RegInit(false.B)
  private val invSet   = RegInit(0.U(idxW.W))
  private val rr       = RegInit(
    VecInit(Seq.fill(sets)(0.U(wayW.W))),
  )

  // L0 Word Buffer

  // Small direct-mapped register L0 word buffer. It is filled from normal
  // cache responses and can answer hits one cycle after request acceptance,
  // while the main L1 remains a 2-cycle BRAM pipeline.
  private val l0Entries = 128
  private val l0IdxW    = log2Ceil(l0Entries)
  private val l0TagW    = 32 - 3 - l0IdxW
  private def l0WordTag(w:   UInt): UInt = w(l0TagW - 1, 0)
  private def l0WordValid(w: UInt): Bool = w(l0TagW)
  private val l0Tag = Mem(l0Entries, UInt((l0TagW + 1).W))
  private val l0Data = Mem(l0Entries, UInt(64.W))
  private val l0Sweep = RegInit(false.B)
  private val l0SweepIdx = RegInit(0.U(l0IdxW.W))

  private def l0Index(addr: UInt): UInt =
    addr(3 + l0IdxW - 1, 3)
  private def l0TagOf(addr: UInt): UInt =
    addr(31, 3 + l0IdxW)

  // Response Queue

  // Fall-through response FIFO with synchronous flush. A hit response can be
  // consumed in the same cycle it is produced, and redirects discard all
  // stale responses so the new target stream can start immediately.
  private val respEntries = Reg(Vec(4, new FetchResp))
  private val respHead    = RegInit(0.U(2.W))
  private val respTail    = RegInit(0.U(2.W))
  private val respStored  = RegInit(0.U(3.W))
  private val respEnq     = Wire(new DecoupledIO(new FetchResp))
  private val respDeq     = Wire(new DecoupledIO(new FetchResp))
  respEnq.valid := false.B
  respEnq.bits  := 0.U.asTypeOf(new FetchResp)
  respDeq.valid := respStored =/= 0.U || respEnq.valid
  if (!p.UseSram) {
    respDeq.bits := Mux(
      respStored =/= 0.U,
      respEntries(respHead),
      respEnq.bits,
    )
  } else {
    respDeq.bits := 0.U.asTypeOf(new FetchResp)
  }
  respEnq.ready := respStored < 4.U || (respDeq.valid && respDeq.ready)
  private val respEnqFire = respEnq.valid && respEnq.ready
  private val respDeqFire = respDeq.valid && respDeq.ready
  when(io.flush) {
    respHead   := 0.U
    respTail   := 0.U
    respStored := 0.U
  }.elsewhen(respEnqFire && respDeqFire) {
    when(respStored === 0.U) {
      // Pure flow-through: the response is consumed without being stored.
    }.otherwise {
      respEntries(respTail) := respEnq.bits
      respTail              := respTail + 1.U
      respHead              := respHead + 1.U
    }
  }.elsewhen(respEnqFire) {
    respEntries(respTail) := respEnq.bits
    respTail              := respTail + 1.U
    respStored            := respStored + 1.U
  }.elsewhen(respDeqFire) {
    respHead   := respHead + 1.U
    respStored := respStored - 1.U
  }

  // Pipeline State

  // Input request register stage and lookup result stage.
  private val s0Valid     = RegInit(false.B)
  private val s0Prefetch  = RegInit(false.B)
  private val s0Addr      = RegInit(0.U(32.W))
  private val s0L0TagIdx  = RegInit(0.U(l0IdxW.W))
  private val s0L0DataIdx = RegInit(0.U(l0IdxW.W))

  private val s1Valid    = RegInit(false.B)
  private val s1Fresh    = RegInit(false.B)
  private val s1Prefetch = RegInit(false.B)
  private val s1Addr     = RegInit(0.U(32.W))
  private val s1Hit      = RegInit(false.B)
  private val s1Way      = RegInit(0.U(wayW.W))
  private val s1Set      = RegInit(0.U(idxW.W))
  private val s1Tag      = RegInit(0.U(tagBits.W))
  private val s1Word     = RegInit(0.U(pairW.W))
  private val s1Victim   = RegInit(0.U(wayW.W))

  // Miss/Refill State

  // Miss/refill state.
  private val sMissReq     = 0.U(1.W)
  private val sMissFill    = 1.U(1.W)
  private val missActive   = RegInit(false.B)
  private val missState    = RegInit(sMissReq)
  private val missPrefetch = RegInit(false.B)
  private val missDiscard  = RegInit(false.B)
  private val missAddr     = RegInit(0.U(32.W))
  private val missSet      = RegInit(0.U(idxW.W))
  private val missTag      = RegInit(0.U(tagBits.W))
  private val missWord     = RegInit(0.U(pairW.W))
  private val missVictim   = RegInit(0.U(wayW.W))
  private val beatIdx      = RegInit(0.U(beatW.W))
  private val fillLow      = RegInit(0.U(32.W))
  private val fillFault    = RegInit(false.B)
  private val missData     = RegInit(0.U(64.W))

  private val geo = new CacheGeometry(offW, idxW, pairW, ways, lineQwords)

  // Geometry & Tag Lookup

  // Combinational lookup for the registered input request.
  private val candidateAddr = s0Addr
  private val candSet       = geo.setOf(candidateAddr)
  private val candTag       = geo.tagOf(candidateAddr)
  private val candWord      = geo.qwordOf(candidateAddr)

  private val tagLookup   = Wire(Vec(ways, UInt(tagBits.W)))
  private val validLookup = Wire(Vec(ways, Bool()))
  private val snoopSet    = geo.setOf(io.snoop.bits.addr)
  private val snoopTag    = geo.tagOf(io.snoop.bits.addr)
  private val candWayHit  =
    VecInit((0 until ways).map(w => validLookup(w) && tagLookup(w) === candTag))
  private val candHit        = candWayHit.asUInt.orR
  private val candWay        = PriorityEncoder(candWayHit.asUInt)
  private val candInvalidWay = VecInit((0 until ways).map(w => !validLookup(w)))
  private val candVictim     = Mux(
    candInvalidWay.asUInt.orR,
    PriorityEncoder(candInvalidWay.asUInt),
    rr(candSet),
  )

  io.flushReady := initDone && !io.invalidate && !invSweep

  // L0 Fast Path

  private val l0ReqTag   = l0TagOf(s0Addr)
  private val l0TagRead  = l0Tag(s0L0TagIdx)
  private val l0TagMatch = l0WordValid(l0TagRead) &&
    l0WordTag(l0TagRead) === l0ReqTag
  private val l0FastSelect = !l0Sweep && !s0Prefetch && !s1Valid && !missActive
  private val l0FastEligible = s0Valid && l0FastSelect && l0TagMatch
  private val l0FastFire     = l0FastEligible && respEnq.ready

  private val hitData = Wire(UInt(64.W))

  private val missLastBeat =
    missActive && missState === sMissFill && beatIdx === (lineWords - 1).U
  private val hitWantsResp  = s1Valid && s1Hit && !s1Prefetch
  private val missWantsResp =
    missLastBeat && io.biu.resp.valid && !missPrefetch && !missDiscard

  private val stageHitDone = s1Valid && s1Hit &&
    (s1Prefetch || respEnq.ready)
  private val stageHold      = s1Valid && s1Hit && !stageHitDone
  private val s1MissStartRaw = s1Valid && !s1Hit && !missActive
  private val s1MissStart    = s1MissStartRaw && !io.flush
  private val s1CanTake      = !s1Valid || stageHitDone
  // The read-stage advance does not need the late flush gate: the s1 update
  // is overridden on flush, and the harmless read keeps the BRAM address off
  // the fetch-prediction/flush timing cone.
  // If an L0 hit cannot use the response queue this cycle, advance it into
  // the normal s1 path instead of holding s0. That keeps s0 acceptance and
  // address capture independent of the L0 hit result.
  private val s0Advance =
    s0Valid && !l0FastFire && !missActive && !s1MissStartRaw && s1CanTake &&
      !tagSramStall
  private val canAcceptNoFlush = Mux(
    s0Valid,
    !missActive && !s1MissStartRaw && s1CanTake,
    true.B,
  )
  private val acceptEnabled = initDone && !invSweep
  private val canAccept     = acceptEnabled && !missActive && !tagSramStall &&
    (io.flush || canAcceptNoFlush)

  // Request Acceptance

  // Elastic one-entry input skid. The external ready depends only on the
  // buffer occupancy (or a flush), not on the L0/tag lookup result or target
  // cache state. When the internal s0 stage can accept immediately the request
  // bypasses the buffer with no added latency; otherwise it is held here.
  private val inBufValid = RegInit(false.B)
  private val inBufAddr  = RegInit(0.U(32.W))
  private val useBuf     = inBufValid && !io.flush
  private val upDemand   = !inBufValid && io.imem.req.valid
  private val upPrefetch =
    !inBufValid && !io.imem.req.valid && io.prefetch.valid
  private val intValid    = useBuf || upDemand || upPrefetch
  private val intPrefetch = upPrefetch
  private val intAddr     = Mux(
    useBuf,
    inBufAddr,
    Mux(upDemand, io.imem.req.bits.addr, io.prefetch.bits.addr),
  )
  // Ready depends only on the registered skid occupancy. A flush with an
  // occupied skid drops the old request and retries the redirect next cycle.
  io.imem.req.ready := acceptEnabled && !inBufValid
  io.prefetch.ready := acceptEnabled && canAccept && !inBufValid &&
    !io.imem.req.valid && !io.flush

  private val acceptPrefetchFlag = intPrefetch
  private val s0Load             = canAccept && intValid
  private val acceptAddr         = intAddr
  val inBufCapture = acceptEnabled && io.imem.req.valid && !inBufValid
  // Keep the address register capture independent of the late flush/s0 load
  // decision. A direct request may write it harmlessly while inBufValid stays
  // clear; only a request actually held in the buffer uses it.
  // Capture whenever the buffer is empty; the address register is ignored
  // unless inBufValid is set, so its enable need not wait for request validity
  // or the PMA decode path.
  when(!inBufValid) {
    inBufAddr := io.imem.req.bits.addr
  }
  when(io.flush) {
    // While the cache is missing or the tag port is occupied by a snoop, it
    // cannot take the redirect request directly; retain it if it was accepted
    // into the empty buffer. Otherwise the old buffer is dropped and a
    // non-missing cache consumes the request in s0.
    inBufValid := inBufCapture && (
      if (p.UseSram) missActive || !s0Load else missActive
    )
  }.elsewhen(inBufValid) {
    when(s0Load) {
      inBufValid := false.B
    }
  }.elsewhen(inBufCapture) {
    when(!s0Load) {
      inBufValid := true.B
    }
  }

  // Data Array Read Port

  // Hold the synchronous data read while a stalled hit waits for queue space.
  private val readEn     = s0Advance || stageHold
  private val dataRdAddr = Mux(
    s0Advance,
    geo.dataAddr(candSet, candWay, candWord),
    geo.dataAddr(s1Set, s1Way, s1Word),
  )
  dataStorage.io.rdAddr := dataRdAddr
  dataStorage.io.rdEn   := readEn
  hitData               := dataStorage.io.rdData

  dataStorage.io.wrEn   := false.B
  dataStorage.io.wrAddr := 0.U
  dataStorage.io.wrData := 0.U

  // Response Enqueue & L0 Fill

  // Response FIFO enqueue from either a hit or the final refill beat.
  private val missFinalData = Wire(UInt(64.W))
  missFinalData := Mux(
    (beatIdx >> 1) === missWord && beatIdx(0) === 1.U,
    Cat(io.biu.resp.bits.data, fillLow),
    missData,
  )
  private val missFinalFault = fillFault || io.biu.resp.bits.fault

  respEnq.valid := hitWantsResp || missWantsResp || l0FastEligible
  // Put the BRAM hit path on the outer mux level; the three sources are
  // mutually exclusive so this changes only the mux topology.
  respEnq.bits.inst := Mux(
    hitWantsResp,
    hitData,
    Mux(l0FastSelect, l0Data(s0L0DataIdx), missFinalData),
  )
  respEnq.bits.fault := Mux(
    hitWantsResp,
    false.B,
    Mux(l0FastSelect, false.B, missFinalFault),
  )
  respEnq.bits.pageFault := false.B

  val hitRespOut = WireDefault(0.U.asTypeOf(new FetchResp))
  if (p.UseSram) {
    // Keep the hit path as a single output mux in ASIC SRAM mode.
    val hitDirect = hitWantsResp && respStored === 0.U
    val otherEnq  = WireDefault(0.U.asTypeOf(new FetchResp))
    otherEnq.inst := Mux(
      l0FastSelect,
      l0Data(s0L0DataIdx),
      missFinalData,
    )
    otherEnq.fault := Mux(l0FastSelect, false.B, missFinalFault)
    val nonHitOut = Mux(respStored === 0.U, otherEnq, respEntries(respHead))
    hitRespOut.inst   := hitData
    io.imem.resp.bits := Mux(hitDirect, hitRespOut, nonHitOut)
  } else {
    io.imem.resp.bits := respDeq.bits
  }

  // Fill the L0 word buffer from cache responses and prefetch hits.
  private val l0FillHit  = hitWantsResp && respEnq.ready && !io.flush
  private val l0FillMiss =
    missWantsResp && respEnq.ready && !missFinalFault
  private val l0FillPref  = s1Valid && s1Hit && s1Prefetch
  private val l0FillValid = (l0FillHit || l0FillMiss || l0FillPref) &&
    !l0Sweep
  private val l0FillAddr =
    Mux(l0FillMiss, missAddr, s1Addr)
  private val l0FillData =
    Mux(l0FillMiss, missFinalData, hitData)
  when(l0FillValid) {
    l0Data(l0Index(l0FillAddr)) := l0FillData
  }

  io.imem.resp.valid := respDeq.valid
  respDeq.ready      := io.imem.resp.ready

  io.stats.hit := (s1Valid && s1Fresh && !s1Prefetch && s1Hit) ||
    l0FastFire
  io.stats.miss := s1Valid && s1Fresh && !s1Prefetch && !s1Hit

  // BIU Interface

  // Bus request/response wiring for the refill state machine.
  BiuUtils.tieIdle(io.biu)
  io.biu.req.valid     := missActive && missState === sMissReq
  io.biu.req.bits.addr := Cat(missAddr(31, offW), 0.U(offW.W))
  io.biu.req.bits.len  := (lineWords - 1).U(4.W)

  private val fillLast      = beatIdx === (lineWords - 1).U
  private val fillCanFinish =
    !fillLast || missPrefetch || missDiscard || respEnq.ready
  io.biu.resp.ready := missActive && missState === sMissFill && fillCanFinish

  // Input Stage

  // Input register stage. Capture address registers whenever the input stage
  // can accept a request, independent of the request-valid path; s0Valid
  // still qualifies the captured payload.
  private val s0Capture = acceptEnabled && !missActive &&
    (io.flush || !s0Valid || s0Advance || l0FastFire)
  when(s0Capture) {
    s0Prefetch  := acceptPrefetchFlag
    s0Addr      := acceptAddr
    s0L0TagIdx  := l0Index(acceptAddr)
    s0L0DataIdx := l0Index(acceptAddr)
  }
  when(io.flush) {
    s0Valid := s0Load
  }.otherwise {
    when(s0Load) {
      s0Valid := true.B
    }.elsewhen(s0Advance || l0FastFire) {
      s0Valid := false.B
    }
  }

  // Lookup & Miss Start

  // Lookup-result stage and miss state updates.
  when(io.flush) {
    s1Valid := false.B
    s1Fresh := false.B
  }.otherwise {
    when(s0Advance) {
      s1Valid    := true.B
      s1Fresh    := true.B
      s1Prefetch := s0Prefetch
      s1Addr     := s0Addr
      s1Hit      := candHit
      s1Way      := candWay
      s1Set      := candSet
      s1Tag      := candTag
      s1Word     := candWord
      s1Victim   := candVictim
    }.otherwise {
      when(s1Valid && s1Fresh) {
        s1Fresh := false.B
      }
      when(stageHitDone || s1MissStart) {
        s1Valid := false.B
      }
    }
  }

  when(s1Valid && s1Hit && !s1Prefetch) {
    rr(s1Set) := (s1Way + 1.U)(wayW - 1, 0)
  }

  // Start a miss when the registered lookup found no matching way.
  when(s1MissStart) {
    missActive   := true.B
    missState    := sMissReq
    missPrefetch := s1Prefetch
    missAddr     := s1Addr
    missSet      := s1Set
    missTag      := s1Tag
    missWord     := s1Word
    missVictim   := s1Victim
    beatIdx      := 0.U
    fillFault    := false.B
    missData     := 0.U
    missDiscard  := false.B
  }

  // Refill & Flush

  when(missActive && missState === sMissReq && io.biu.req.fire) {
    missState := sMissFill
    beatIdx   := 0.U
    fillFault := false.B
  }

  when(missActive && missState === sMissFill && io.biu.resp.fire) {
    fillFault := missFinalFault
    when(beatIdx(0) === 1.U) {
      dataStorage.io.wrEn   := true.B
      dataStorage.io.wrAddr :=
        geo.dataAddr(missSet, missVictim, (beatIdx >> 1)(pairW - 1, 0))
      dataStorage.io.wrData := Cat(io.biu.resp.bits.data, fillLow)
      when((beatIdx >> 1) === missWord) {
        missData := Cat(io.biu.resp.bits.data, fillLow)
      }
    }.otherwise {
      fillLow := io.biu.resp.bits.data
    }
    when(fillLast) {
      when(!missFinalFault) {
        rr(missSet) := (missVictim + 1.U)(wayW - 1, 0)
      }
      missActive  := false.B
      missState   := sMissReq
      beatIdx     := 0.U
      missDiscard := false.B
    }.otherwise {
      beatIdx := beatIdx + 1.U
    }
  }

  when(io.flush && missActive) {
    // Keep the refill running to warm the cache, but drop its response: the
    // fetch unit has reset its metadata and will only accept the new stream.
    missDiscard :=
      !(missState === sMissFill && io.biu.resp.fire &&
        fillLast)
  }

  // Invalidate Sweep

  when(io.invalidate) {
    s0Valid     := false.B
    s1Valid     := false.B
    s1Fresh     := false.B
    missActive  := false.B
    missState   := sMissReq
    beatIdx     := 0.U
    missDiscard := false.B
  }

  // Remote coherence invalidation clears the tiny L0 word buffer wholesale.
  // A short sweep clears the valid bits while the L0 fast path is bypassed.
  when(io.snoop.fire && !l0Sweep) {
    l0Sweep    := true.B
    l0SweepIdx := 0.U
  }.elsewhen(l0Sweep) {
    when(l0SweepIdx === (l0Entries - 1).U) {
      l0Sweep    := false.B
      l0SweepIdx := 0.U
    }.otherwise {
      l0SweepIdx := l0SweepIdx + 1.U
    }
  }

  // Idle & Stats

  io.idle := initDone && !invSweep && !tagSramBusy && !s0Valid && !s1Valid &&
    !missActive && respStored === 0.U

  // Tag Metadata Update

  // Tag-word metadata write port: reset clear, invalidation sweep, victim
  // clear, fill install and snoop invalidate are serialized onto one write
  // per way.
  private val initActive = !initDone
  when(initActive) {
    when(initSet === (sets - 1).U) {
      initDone := true.B
      initSet  := 0.U
    }.otherwise {
      initSet := initSet + 1.U
    }
  }
  when(io.invalidate && initDone) {
    invSweep := true.B
    invSet   := 0.U
  }.elsewhen(invSweep) {
    when(invSet === (sets - 1).U) {
      invSweep := false.B
      invSet   := 0.U
    }.otherwise {
      invSet := invSet + 1.U
    }
  }
  private val fillDone = missActive && missState === sMissFill &&
    io.biu.resp.fire && fillLast
  private val fillInstall = fillDone && !missFinalFault
  private val clearSweep  = initActive || invSweep
  private val clearAddr   = Mux(initActive, initSet, invSet)

  if (!p.UseSram) {
    val ts = tagStorage.get
    ts.io.extraReadSet := 0.U
    ts.io.mainReadSet  := candSet
    tagLookup          := ts.io.mainTags
    validLookup        := ts.io.mainVals
    ts.io.snoopReadSet := snoopSet
    io.snoop.ready     := initDone && !io.invalidate && !clearSweep && !fillDone
    val snoopFire  = io.snoop.fire
    val snoopMatch = VecInit((0 until ways).map(w =>
      ts.io.snoopVals(w) && ts.io.snoopTags(w) === snoopTag,
    ))
    ts.io.tagWrEn   := fillInstall
    ts.io.tagWrSet  := missSet
    ts.io.tagWrWay  := missVictim
    ts.io.tagWrData := missTag
    for (w <- 0 until ways) {
      val fillWr      = fillDone && missVictim === w.U
      val snoopWr     = snoopFire && snoopMatch(w)
      val validWrEn   = clearSweep || fillWr || snoopWr
      val validWrAddr = Mux(
        clearSweep,
        clearAddr,
        Mux(fillDone, missSet, snoopSet),
      )
      val validWrData = !clearSweep && fillDone && !missFinalFault
      ts.io.validWrEn(w)   := validWrEn
      ts.io.validWrAddr(w) := validWrAddr
      ts.io.validWrData(w) := validWrData
      ts.io.dirtyWrEn(w)   := false.B
      ts.io.dirtyWrAddr(w) := 0.U
      ts.io.dirtyWrData(w) := false.B
    }
  } else {
    val ts           = tagSram.get
    val wordW        = CacheTagWord.width(ways, tagBits)
    val idle         = 0.U(2.W)
    val capture      = 1.U(2.W)
    val write        = 2.U(2.W)
    val snoopState   = RegInit(idle)
    val snoopSetReg  = RegInit(0.U(idxW.W))
    val snoopTagReg  = RegInit(0.U(tagBits.W))
    val snoopMaskReg = RegInit(0.U(wordW.W))

    val snoopStart = initDone && io.snoop.valid && snoopState === idle &&
      !clearSweep && !fillDone && !io.invalidate
    val snoopActive    = snoopState =/= idle || snoopStart
    val snoopWriteFire = snoopState === write && !clearSweep && !fillDone
    io.snoop.ready := snoopWriteFire

    val captureTags  = CacheTagWord.tags(ts.io.rdWord, ways, tagBits)
    val captureVals  = CacheTagWord.vals(ts.io.rdWord, ways, tagBits)
    val captureMatch = VecInit((0 until ways).map(w =>
      captureVals(w) && captureTags(w) === snoopTagReg,
    ))
    val captureMask = (0 until ways).map { w =>
      val validBit = CacheTagWord.wayMask(
        ways,
        tagBits,
        w,
        includeTag = false,
        includeValid = true,
        includeDirty = false,
      )
      Mux(captureMatch(w), validBit, 0.U(wordW.W))
    }.reduce(_ | _)

    when(io.invalidate && initDone) {
      snoopState := idle
    }.elsewhen(snoopState === idle) {
      when(snoopStart) {
        snoopSetReg := snoopSet
        snoopTagReg := snoopTag
        snoopState  := capture
      }
    }.elsewhen(snoopState === capture) {
      snoopMaskReg := captureMask
      snoopState   := write
    }.elsewhen(snoopState === write) {
      when(snoopWriteFire) {
        snoopState := idle
      }
    }

    // Fill install writes only the victim way's packed fields.
    val fillWord = Mux1H((0 until ways).map { w =>
      val tags =
        Seq.tabulate(ways)(i => if (i == w) missTag else 0.U(tagBits.W))
      val vals  = Seq.tabulate(ways)(i => (i == w).B)
      val dirts = Seq.fill(ways)(false.B)
      (missVictim === w.U) ->
        CacheTagWord.pack(ways, tagBits, tags, vals, dirts)
    })
    val fillMask = Mux1H((0 until ways).map { w =>
      (missVictim === w.U) -> CacheTagWord.wayMask(ways, tagBits, w)
    })

    val mainRdEn = s0Load
    // The tag macro is read every cycle; writes override the address in the
    // adapter. Prefetch is tied off in the SoC, so the address can bypass the
    // demand-valid select and stay off the fetch-response timing cone.
    val tagReadAddr  = Mux(inBufValid, inBufAddr, io.imem.req.bits.addr)
    val mainRdSet    = geo.setOf(tagReadAddr)
    val allValidMask = CacheTagWord.allValidMask(ways, tagBits)

    val tagRdEn   = WireDefault(false.B)
    val tagRdSet  = WireDefault(0.U(idxW.W))
    val tagWrEn   = WireDefault(false.B)
    val tagWrSet  = WireDefault(0.U(idxW.W))
    val tagWrWord = WireDefault(0.U(wordW.W))
    val tagWrMask = WireDefault(0.U(wordW.W))

    tagRdEn := true.B
    when(snoopStart) {
      tagRdSet := snoopSet
    }.otherwise {
      tagRdSet := mainRdSet
    }

    when(clearSweep) {
      tagWrEn   := true.B
      tagWrSet  := clearAddr
      tagWrWord := 0.U
      tagWrMask := allValidMask
    }.elsewhen(fillInstall) {
      tagWrEn   := true.B
      tagWrSet  := missSet
      tagWrWord := fillWord
      tagWrMask := fillMask
    }.elsewhen(snoopWriteFire) {
      tagWrEn   := snoopMaskReg.orR
      tagWrSet  := snoopSetReg
      tagWrWord := 0.U
      tagWrMask := snoopMaskReg
    }

    ts.io.rdEn   := tagRdEn
    ts.io.rdSet  := tagRdSet
    ts.io.wrEn   := tagWrEn
    ts.io.wrSet  := tagWrSet
    ts.io.wrWord := tagWrWord
    ts.io.wrMask := tagWrMask

    // Keep the current request's tag word stable while s0 is stalled. If a
    // write updates the same set, apply the masked write to the held word too.
    val holdValid = RegInit(false.B)
    val holdWord  = Reg(UInt(wordW.W))
    val mainWord  = Mux(holdValid, holdWord, ts.io.rdWord)
    tagLookup   := CacheTagWord.tags(mainWord, ways, tagBits)
    validLookup := CacheTagWord.vals(mainWord, ways, tagBits)

    val writeHitsHoldSet = tagWrEn && tagWrSet === candSet
    val mergedMainWord   =
      Mux(
        writeHitsHoldSet,
        CacheTagWord.merge(mainWord, tagWrWord, tagWrMask),
        mainWord,
      )
    val s0HeldNext = !io.flush && s0Valid && !mainRdEn && !s0Advance &&
      !l0FastFire
    when(mainRdEn) {
      holdValid := false.B
    }.elsewhen(s0HeldNext) {
      when(holdValid) {
        when(writeHitsHoldSet) {
          holdWord := CacheTagWord.merge(holdWord, tagWrWord, tagWrMask)
        }
      }.otherwise {
        holdWord  := mergedMainWord
        holdValid := true.B
      }
    }.otherwise {
      holdValid := false.B
    }

    tagSramStall := snoopActive
    tagSramBusy  := snoopActive
  }

  // L0 Tag Update

  // L0 tag/valid array clear sweep on init, global invalidate and snoop.
  private val initL0Clear = initActive && initSet < l0Entries.U
  private val invL0Clear  = invSweep && invSet < l0Entries.U
  private val l0TagWrEn   = initL0Clear || invL0Clear || l0Sweep || l0FillValid
  when(l0TagWrEn) {
    l0Tag.write(
      Mux(
        initActive,
        initSet(l0IdxW - 1, 0),
        Mux(
          invSweep,
          invSet(l0IdxW - 1, 0),
          Mux(l0Sweep, l0SweepIdx, l0Index(l0FillAddr)),
        ),
      ),
      Mux(
        initActive || invSweep || l0Sweep,
        0.U,
        Cat(1.U(1.W), l0TagOf(l0FillAddr)),
      ),
    )
  }
}
