package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.FetchResp
import hamshot.HamshotParameter
import hamshot.biu.BiuClient
import hamshot.biu.BiuWriteData

class L1ICacheIO(implicit p: HamshotParameter) extends Bundle {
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
class L1ICache(implicit p: HamshotParameter) extends Module {
  val io = IO(new L1ICacheIO)

  private val c          = p.L1Cache.I
  private val sets       = c.Sets
  private val ways       = c.Ways
  private val tagBits    = c.TagBits
  private val lineWords  = c.LineWords
  private val lineQwords = c.LineQwords
  private val offW       = c.OffsetWidth
  private val idxW       = c.SetWidth
  private val wayW       = c.WayWidth
  private val pairW      = math.max(1, log2Ceil(lineQwords))
  private val beatW      = log2Ceil(lineWords)

  // Tags are small asynchronous read NORAMs (distributed RAM) so the incoming
  // address can be compared before the synchronous BRAM data read is issued.
  private val tagMem  = Seq.fill(ways)(Mem(sets, UInt(tagBits.W)))
  private val dataMem = Seq.fill(ways)(
    SyncReadMem(sets * lineQwords, UInt(64.W)),
  )
  private val valid = RegInit(
    VecInit(Seq.fill(ways)(VecInit(Seq.fill(sets)(false.B)))),
  )
  private val rr = RegInit(
    VecInit(Seq.fill(sets)(0.U(wayW.W))),
  )

  // Small direct-mapped register L0 word buffer. It is filled from normal
  // cache responses and can answer hits one cycle after request acceptance,
  // while the main L1 remains a 2-cycle BRAM pipeline.
  private val l0Entries = 32
  private val l0IdxW    = log2Ceil(l0Entries)
  private val l0TagW    = 32 - 3 - l0IdxW
  private val l0Valid   = RegInit(VecInit(Seq.fill(l0Entries)(false.B)))
  private val l0Tag     = Mem(l0Entries, UInt(l0TagW.W))
  private val l0Data    = Mem(l0Entries, UInt(64.W))

  private def l0Index(addr: UInt): UInt =
    addr(3 + l0IdxW - 1, 3)
  private def l0TagOf(addr: UInt): UInt =
    addr(31, 3 + l0IdxW)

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
  respDeq.bits  := Mux(
    respStored =/= 0.U,
    respEntries(respHead),
    respEnq.bits,
  )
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

  // Input request register stage and lookup result stage.
  private val s0Valid    = RegInit(false.B)
  private val s0Prefetch = RegInit(false.B)
  private val s0Addr     = RegInit(0.U(32.W))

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

  // Miss/refill state.
  private val mReq         = 0.U(1.W)
  private val mFill        = 1.U(1.W)
  private val missActive   = RegInit(false.B)
  private val missState    = RegInit(mReq)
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

  private def setOf(addr: UInt): UInt =
    addr(offW + idxW - 1, offW)
  private def tagOf(addr: UInt): UInt =
    addr(31, offW + idxW)
  private def wordOf(addr: UInt): UInt =
    if (lineQwords > 1) (addr >> 3)(pairW - 1, 0) else 0.U(pairW.W)
  private def dataAddr(set: UInt, word: UInt): UInt =
    if (lineQwords > 1) Cat(set, word)
    else set

  // Combinational lookup for the registered input request.
  private val candidateAddr = s0Addr
  private val candSet       = setOf(candidateAddr)
  private val candTag       = tagOf(candidateAddr)
  private val candWord      = wordOf(candidateAddr)

  private val tagLookup = VecInit((0 until ways).map(w => tagMem(w)(candSet)))
  private val snoopSet  = setOf(io.snoop.bits.addr)
  private val snoopTag  = tagOf(io.snoop.bits.addr)
  private val snoopTags = VecInit((0 until ways).map(w => tagMem(w)(snoopSet)))
  io.snoop.ready := true.B
  private val candWayHit = VecInit((0 until ways).map { w =>
    valid(w)(candSet) && tagLookup(w) === candTag
  })
  private val candHit        = candWayHit.asUInt.orR
  private val candWay        = PriorityEncoder(candWayHit.asUInt)
  private val candInvalidWay = VecInit(
    (0 until ways).map(w => !valid(w)(candSet)),
  )
  private val candVictim = Mux(
    candInvalidWay.asUInt.orR,
    PriorityEncoder(candInvalidWay.asUInt),
    rr(candSet),
  )

  io.flushReady := !io.invalidate
  private val l0ReqIdx = l0Index(s0Addr)
  private val l0ReqTag = l0TagOf(s0Addr)
  private val l0Hit    = s0Valid && l0Valid(l0ReqIdx) &&
    l0Tag(l0ReqIdx) === l0ReqTag
  private val l0FastSelect   = s0Valid && !s0Prefetch && !s1Valid && !missActive
  private val l0FastEligible = l0FastSelect && l0Hit
  private val l0FastFire     = l0FastEligible && respEnq.ready

  private val dataRead = Wire(Vec(ways, UInt(64.W)))
  private val hitData  = dataRead(s1Way)

  private val missLastBeat =
    missActive && missState === mFill && beatIdx === (lineWords - 1).U
  private val hitWantsResp  = s1Valid && s1Hit && !s1Prefetch
  private val missWantsResp =
    missLastBeat && io.biu.resp.valid && !missPrefetch && !missDiscard

  private val stageHitDone = s1Valid && s1Hit &&
    (s1Prefetch || respEnq.ready)
  private val stageHold      = s1Valid && s1Hit && !stageHitDone
  private val s1MissStartRaw = s1Valid && !s1Hit && !missActive
  private val s1MissStart    = s1MissStartRaw && !io.flush
  private val s1CanTake      = !s1Valid || stageHitDone
  private val s0Advance      =
    s0Valid && !l0FastEligible && !missActive && !s1MissStartRaw &&
      s1CanTake && !io.flush
  private val s0WillFree       = !s0Valid || s0Advance || l0FastFire
  private val l0FastStall      = l0FastEligible && !respEnq.ready
  private val canAcceptNoFlush = Mux(
    s0Valid,
    Mux(
      l0FastEligible,
      respEnq.ready,
      !missActive && !s1MissStartRaw && s1CanTake,
    ),
    true.B,
  )
  private val canAccept = !missActive &&
    (io.flush || canAcceptNoFlush)

  io.imem.req.ready := canAccept
  io.prefetch.ready := canAccept && !io.imem.req.valid

  private val acceptDemand       = io.imem.req.fire
  private val acceptPrefetchFlag =
    !io.imem.req.valid && io.prefetch.valid
  private val s0Load =
    canAccept && (io.imem.req.valid || io.prefetch.valid)
  private val acceptAddr = Mux(
    acceptDemand,
    io.imem.req.bits.addr,
    io.prefetch.bits.addr,
  )

  // Hold the synchronous data read while a stalled hit waits for queue space.
  private val readEn     = s0Advance || stageHold
  private val dataRdAddr = Mux(
    s0Advance,
    dataAddr(candSet, candWord),
    dataAddr(s1Set, s1Word),
  )
  for (w <- 0 until ways) {
    dataRead(w) := dataMem(w).read(dataRdAddr, readEn)
  }

  // Response FIFO enqueue from either a hit or the final refill beat.
  private val missFinalData = Wire(UInt(64.W))
  missFinalData := Mux(
    (beatIdx >> 1) === missWord && beatIdx(0) === 1.U,
    Cat(io.biu.resp.bits.data, fillLow),
    missData,
  )
  private val missFinalFault = fillFault || io.biu.resp.bits.fault

  respEnq.valid     := hitWantsResp || missWantsResp || l0FastEligible
  respEnq.bits.inst := Mux(
    missWantsResp,
    missFinalData,
    Mux(l0FastSelect, l0Data(l0ReqIdx), hitData),
  )
  respEnq.bits.fault := Mux(
    missWantsResp,
    missFinalFault,
    false.B,
  )
  respEnq.bits.pageFault := false.B

  // Fill the L0 word buffer from cache responses and prefetch hits.
  private val l0FillHit  = hitWantsResp && respEnq.ready && !io.flush
  private val l0FillMiss =
    missWantsResp && respEnq.ready && !missFinalFault
  private val l0FillPref  = s1Valid && s1Hit && s1Prefetch
  private val l0FillValid = l0FillHit || l0FillMiss || l0FillPref
  private val l0FillAddr  =
    Mux(l0FillMiss, missAddr, s1Addr)
  private val l0FillData =
    Mux(l0FillMiss, missFinalData, hitData)
  when(l0FillValid) {
    l0Valid(l0Index(l0FillAddr)) := true.B
    l0Tag(l0Index(l0FillAddr))   := l0TagOf(l0FillAddr)
    l0Data(l0Index(l0FillAddr))  := l0FillData
  }

  io.imem.resp.valid := respDeq.valid
  io.imem.resp.bits  := respDeq.bits
  respDeq.ready      := io.imem.resp.ready

  io.stats.hit := (s1Valid && s1Fresh && !s1Prefetch && s1Hit) ||
    l0FastFire
  io.stats.miss := s1Valid && s1Fresh && !s1Prefetch && !s1Hit

  // Bus request/response wiring for the refill state machine.
  io.biu.req.valid          := missActive && missState === mReq
  io.biu.req.bits.write     := false.B
  io.biu.req.bits.addr      := Cat(missAddr(31, offW), 0.U(offW.W))
  io.biu.req.bits.len       := (lineWords - 1).U(4.W)
  io.biu.req.bits.atomic    := false.B
  io.biu.req.bits.atomicOp  := 0.U
  io.biu.req.bits.atomicSrc := 0.U
  io.biu.wdata.valid        := false.B
  io.biu.wdata.bits         := 0.U.asTypeOf(new BiuWriteData)

  private val fillLast      = beatIdx === (lineWords - 1).U
  private val fillCanFinish =
    !fillLast || missPrefetch || missDiscard || respEnq.ready
  io.biu.resp.ready := missActive && missState === mFill && fillCanFinish

  // Input register stage.
  when(io.flush) {
    s0Valid := s0Load
    when(s0Load) {
      s0Prefetch := acceptPrefetchFlag
      s0Addr     := acceptAddr
    }
  }.otherwise {
    when(s0Load) {
      s0Valid    := true.B
      s0Prefetch := acceptPrefetchFlag
      s0Addr     := acceptAddr
    }.elsewhen(s0Advance || l0FastFire) {
      s0Valid := false.B
    }
  }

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
    missState    := mReq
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
    for (w <- 0 until ways) {
      when(s1Victim === w.U) {
        valid(w)(s1Set) := false.B
      }
    }
  }

  when(missActive && missState === mReq && io.biu.req.fire) {
    missState := mFill
    beatIdx   := 0.U
    fillFault := false.B
  }

  when(missActive && missState === mFill && io.biu.resp.fire) {
    fillFault := missFinalFault
    when(beatIdx(0) === 1.U) {
      for (w <- 0 until ways) {
        when(missVictim === w.U) {
          dataMem(w).write(
            dataAddr(missSet, (beatIdx >> 1)(pairW - 1, 0)),
            Cat(io.biu.resp.bits.data, fillLow),
          )
        }
      }
      when((beatIdx >> 1) === missWord) {
        missData := Cat(io.biu.resp.bits.data, fillLow)
      }
    }.otherwise {
      fillLow := io.biu.resp.bits.data
    }
    when(fillLast) {
      when(!missFinalFault) {
        for (w <- 0 until ways) {
          when(missVictim === w.U) {
            tagMem(w).write(missSet, missTag)
            valid(w)(missSet) := true.B
          }
        }
        rr(missSet) := (missVictim + 1.U)(wayW - 1, 0)
      }
      missActive  := false.B
      missState   := mReq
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
      !(missState === mFill && io.biu.resp.fire &&
        fillLast)
  }

  when(io.invalidate) {
    for (w <- 0 until ways; s <- 0 until sets) {
      valid(w)(s) := false.B
    }
    for (i <- 0 until l0Entries) {
      l0Valid(i) := false.B
    }
    s0Valid     := false.B
    s1Valid     := false.B
    s1Fresh     := false.B
    missActive  := false.B
    missState   := mReq
    beatIdx     := 0.U
    missDiscard := false.B
  }

  // Remote coherence invalidation. The snoop only removes directory state;
  // requests already accepted before the snoop may still complete.
  when(io.snoop.fire) {
    for (w <- 0 until ways) {
      when(valid(w)(snoopSet) && snoopTags(w) === snoopTag) {
        valid(w)(snoopSet) := false.B
      }
    }
    // The tiny L0 word buffer is logically part of L1; invalidate it
    // wholesale on any snoop to avoid replicating the directory there.
    for (i <- 0 until l0Entries) {
      l0Valid(i) := false.B
    }
  }

  io.idle := !s0Valid && !s1Valid && !missActive && respStored === 0.U
}
