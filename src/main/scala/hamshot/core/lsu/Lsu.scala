package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RobConfig
import hamshot.core.rob.StoreViewEntry
import hamshot.isa.OpClass
import hamshot.isa.TrapCause
import hamshot.utils.CoreUtils.wrapAdd

class LsuSync extends Bundle {
  val valid  = Bool()
  val exc    = Bool()
  val cause  = UInt(6.W)
  val tval   = UInt(32.W)
  val nextPc = UInt(32.W)
  val store  = Bool()
  val stAddr = UInt(32.W)
  val stData = UInt(32.W)
  val stStrb = UInt(4.W)
  val stEff  = UInt(32.W)
}

/** Narrow execution snapshot handed from the issue stage to the LSU. */
class LsuReq extends Bundle {
  val pc        = UInt(32.W)
  val len       = UInt(3.W)
  val src1Val   = UInt(32.W)
  val src2Val   = UInt(32.W)
  val fpSrc2Val = UInt(32.W)
  val imm       = UInt(32.W)
  val funct3    = UInt(3.W)
  val opClass   = OpClass()
  val useFpRs2  = Bool()
}

class LoadQueueEntry(implicit p: HamshotParameter) extends Bundle {
  val idx    = UInt(RobConfig.IdxWidth.W)
  val addr   = UInt(32.W)
  val eff    = UInt(32.W)
  val nextPc = UInt(32.W)
  val funct3 = UInt(3.W)
}

class LsuIO(implicit p: HamshotParameter) extends Bundle {
  val dmem = new DataPort

  val storeView = Input(Vec(RobConfig.Depth, new StoreViewEntry))
  val headStore = Input(new HeadStoreView)
  val head      = Input(UInt(RobConfig.IdxWidth.W))

  val reqValid = Input(Bool())
  val reqIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val reqEntry = Input(new LsuReq)

  val trapValid   = Input(Bool())
  val branchFlush = Input(Bool())

  val comp             = Output(new Completion)
  val sync             = Output(new LsuSync)
  val loadWakeBpValid  = Output(Bool())
  val loadWakeBpIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val loadWakeMemValid = Output(Bool())
  val loadWakeMemIdx   = Output(UInt(RobConfig.IdxWidth.W))
  val loadDoneValid    = Output(Bool())
  val loadDoneIdx      = Output(UInt(RobConfig.IdxWidth.W))
  val loadDoneResult   = Output(UInt(32.W))

  val startValid = Output(Bool())
  val startIdx   = Output(UInt(RobConfig.IdxWidth.W))

  val memIdle            = Output(Bool())
  val memBusy            = Output(Bool())
  val loadRespTake       = Output(Bool())
  val loadCompleteNext   = Output(Bool())
  val storeRespHandshake = Output(Bool())
  val storeRetire        = Output(Bool())
  val storeFault         = Output(Bool())
  val storeIdx           = Output(UInt(RobConfig.IdxWidth.W))
  val loadFull           = Output(Bool())
}

/**
  * Load/store unit: address/alignment checks, store data formatting,
  * store-to-load forwarding, load result pipeline and data-port state machine.
  *
  * Loads are split into two stages: execute computes address/alignment and a
  * fast byte-coverage mask; the next stage performs the forwarding-data select
  * (or bus-response merge) from registered load metadata and captures the
  * completed result in a registered completion slot. A one-cycle lookahead mask
  * lets dependent instructions issue before the completion register is written,
  * preserving the original load-to-use latency.
  */
class Lsu(implicit p: HamshotParameter) extends Module {
  val io = IO(new LsuIO)

  val stIdle     = RegInit(true.B)
  val stLoadReq  = RegInit(false.B)
  val stLoadRsp  = RegInit(false.B)
  val stStoReq   = RegInit(false.B)
  val stStoRsp   = RegInit(false.B)
  val memIdx     = RegInit(0.U(RobConfig.IdxWidth.W))
  val memIdxOh   = RegInit(0.U(RobConfig.Depth.W))
  val memBelow   = RegInit(0.U(RobConfig.Depth.W))
  val memEffAddr = RegInit(0.U(32.W))
  val memNextPc  = RegInit(0.U(32.W))
  val memFunct3  = RegInit(0.U(3.W))
  val reqAddrReg = RegInit(0.U(32.W))
  val reqDataReg = RegInit(0.U(32.W))
  val reqStrbReg = RegInit(0.U(4.W))

  val bpValid   = RegInit(false.B)
  val bpIdx     = RegInit(0.U(RobConfig.IdxWidth.W))
  val bpIdxOh   = RegInit(0.U(RobConfig.Depth.W))
  val bpBelow   = RegInit(0.U(RobConfig.Depth.W))
  val bpEffAddr = RegInit(0.U(32.W))
  val bpFunct3  = RegInit(0.U(3.W))
  val bpNextPc  = RegInit(0.U(32.W))

  val ldDoneValid  = RegInit(false.B)
  val ldDoneExc    = RegInit(false.B)
  val ldDoneIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val ldDoneOh     = RegInit(0.U(RobConfig.Depth.W))
  val ldDoneResult = RegInit(0.U(32.W))
  val ldDoneNextPc = RegInit(0.U(32.W))
  val ldDoneTval   = RegInit(0.U(32.W))

  val lqDepth   = 4
  val lqEntries = RegInit(
    VecInit(Seq.fill(lqDepth)(0.U.asTypeOf(new LoadQueueEntry))),
  )
  val lqHeadPtr = RegInit(0.U(3.W))
  val lqTailPtr = RegInit(0.U(3.W))
  val lqHead    = lqHeadPtr(1, 0)
  val lqTail    = lqTailPtr(1, 0)
  val lqEmpty   = lqHeadPtr === lqTailPtr
  val lqFull    =
    lqHeadPtr(2) =/= lqTailPtr(2) && lqHeadPtr(1, 0) === lqTailPtr(1, 0)

  val e0 = io.reqEntry

  val headStoreReadyComb = io.headStore.ready
  val headStoreReadyReg  = RegInit(false.B)
  val headStoreReady     = headStoreReadyReg

  val loadAddr    = e0.src1Val + e0.imm
  val loadAligned = WireDefault(true.B)
  switch(e0.funct3) {
    is("b001".U)(loadAligned := loadAddr(0) === 0.U)
    is("b101".U)(loadAligned := loadAddr(0) === 0.U)
    is("b010".U)(loadAligned := loadAddr(1, 0) === 0.U)
  }

  val storeAddr    = e0.src1Val + e0.imm
  val storeAligned = WireDefault(true.B)
  val storeStrb    = WireDefault("b0001".U(4.W))
  switch(e0.funct3) {
    is("b000".U)(storeStrb := ("b0001".U(4.W) << storeAddr(1, 0)))
    is("b001".U) {
      storeAligned := storeAddr(0) === 0.U
      storeStrb    := ("b0011".U(4.W) << storeAddr(1, 0))
    }
    is("b010".U) {
      storeAligned := storeAddr(1, 0) === 0.U
      storeStrb    := "b1111".U
    }
  }
  val storeDataRaw =
    if (p.ExtF) Mux(e0.useFpRs2, e0.fpSrc2Val, e0.src2Val)
    else e0.src2Val
  val storeDataShifted = storeDataRaw << Cat(storeAddr(1, 0), 0.U(3.W))
  val storeData        = storeDataShifted(31, 0)

  val loadWordAddr = Cat(loadAddr(31, 2), 0.U(2.W))

  def eqWord30(a: UInt, b: UInt): Bool = {
    val chunks = (0 until 10).map(k =>
      a(3 * k + 2, 3 * k) === b(3 * k + 2, 3 * k),
    )
    val g0 = chunks.slice(0, 5).reduce(_ && _)
    val g1 = chunks.slice(5, 10).reduce(_ && _)
    g0 && g1
  }

  def or16(xs: Seq[Bool]): Bool = {
    val u = VecInit(xs).asUInt
    u(5, 0).orR || u(11, 6).orR || u(15, 12).orR
  }

  // Fast execute-stage byte-coverage mask: only address/strb comparison is
  // needed to decide whether the load is fully store-forwarded.
  val loadDist    = (io.reqIdx - io.head)(RobConfig.IdxWidth - 1, 0)
  val loadWordTag = loadWordAddr(31, 2)
  val execAddrEq  = Wire(Vec(RobConfig.Depth, Bool()))
  val execStrb    = Wire(Vec(RobConfig.Depth, UInt(4.W)))
  for (i <- 0 until RobConfig.Depth) {
    val st         = io.storeView(i)
    val olderDelta = (io.reqIdx - i.U)(RobConfig.IdxWidth - 1, 0)
    val olderOk    = st.valid && olderDelta =/= 0.U && olderDelta <= loadDist
    execAddrEq(i) := eqWord30(st.targetAddr(31, 2), loadWordTag)
    execStrb(i)   := Mux(olderOk, st.stStrb, 0.U(4.W))
  }
  val execFwdMask = Wire(Vec(4, Bool()))
  for (bi <- 0 until 4) {
    execFwdMask(bi) := or16(
      (0 until RobConfig.Depth).map(i =>
        execStrb(i)(bi) && execAddrEq(i),
      ),
    )
  }
  val execByteMask = Mux(
    loadAddr(1, 0) === 0.U,
    "b0001".U(4.W),
    Mux(
      loadAddr(1, 0) === 1.U,
      "b0010".U(4.W),
      Mux(loadAddr(1, 0) === 2.U, "b0100".U(4.W), "b1000".U(4.W)),
    ),
  )
  val execNeedMask = Mux(
    e0.funct3(1, 0) === 0.U,
    execByteMask,
    Mux(
      e0.funct3(1, 0) === 1.U,
      Mux(loadAddr(1), "b1100".U(4.W), "b0011".U(4.W)),
      "b1111".U(4.W),
    ),
  )
  val execFwdMiss    = (execNeedMask & ~execFwdMask.asUInt).orR
  val execFwdCovered = !execFwdMiss

  val isLoad    = e0.opClass === OpClass.load
  val isStore   = e0.opClass === OpClass.store
  val loadStart = io.reqValid && isLoad && loadAligned
  val loadMisal = io.reqValid && isLoad && !loadAligned

  val busRespValid       = stLoadRsp && io.dmem.resp.valid
  val loadRespTake       = busRespValid && !bpValid && !io.branchFlush
  val storeRespHandshake = stStoRsp && io.dmem.resp.valid
  val storeRetire        =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  headStoreReadyReg := headStoreReadyComb && !storeRetire && !io.trapValid

  val storeCommitStart =
    headStoreReady && stIdle && !io.trapValid && !io.branchFlush

  val missCond        = execFwdMiss || storeRetire
  val loadBypassStart = loadStart && !missCond
  val loadMissStart   = loadStart && missCond
  val storeExecStart  = io.reqValid && isStore && storeAligned
  val storeMisal      = io.reqValid && isStore && !storeAligned

  val respDone = io.dmem.resp.valid
  val qHead    = lqEntries(lqHead)

  val idleStoreReq      = storeCommitStart
  val idleQueuedLoadReq =
    stIdle && !storeCommitStart && !lqEmpty && !io.trapValid
  val directLoadSlot    = stIdle && !storeCommitStart && lqEmpty
  val idleDirectLoadReq =
    directLoadSlot && !io.trapValid && loadMissStart
  val directReq  = idleStoreReq || idleQueuedLoadReq || idleDirectLoadReq
  val directAddr = Mux(
    idleStoreReq,
    io.headStore.targetAddr,
    Mux(idleQueuedLoadReq, qHead.addr, loadWordAddr),
  )

  val lqSlotWrite      = loadStart && !io.trapValid
  val lqPop            = idleQueuedLoadReq
  val loadCompleteNext = false.B

  val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx    := io.reqIdx
  lqPushEntry.addr   := loadWordAddr
  lqPushEntry.eff    := loadAddr
  lqPushEntry.nextPc := e0.pc + e0.len
  lqPushEntry.funct3 := e0.funct3

  val comp = WireDefault(0.U.asTypeOf(new Completion))
  val sync = WireDefault(0.U.asTypeOf(new LsuSync))

  when(loadMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.LoadAddressMisaligned.U
    sync.tval  := loadAddr
  }
  when(storeMisal) {
    sync.valid := true.B
    sync.exc   := true.B
    sync.cause := TrapCause.StoreAddressMisaligned.U
    sync.tval  := storeAddr
  }
  when(storeExecStart) {
    sync.valid  := true.B
    sync.nextPc := Cat(storeAddr(31, 2), 0.U(2.W))
    sync.store  := true.B
    sync.stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    sync.stData := storeData
    sync.stStrb := storeStrb
    sync.stEff  := storeAddr
  }

  // Next-stage load processing: bus response has priority over a pending
  // bypass load; the bypass entry is held one cycle and loads are stalled if
  // both would otherwise need the single completion slot/destination.
  val procBusRaw   = busRespValid && !bpValid
  val procSelValid = busRespValid || bpValid
  val procActual   = bpValid || (busRespValid && !io.branchFlush)
  val procIdx      = Mux(bpValid, bpIdx, memIdx)
  val procIdxOh    = Mux(bpValid, bpIdxOh, memIdxOh)
  val procEff      = Mux(bpValid, bpEffAddr, memEffAddr)
  val procNextPc   = Mux(bpValid, bpNextPc, memNextPc)
  val procWordAddr = Cat(procEff(31, 2), 0.U(2.W))

  def highest16(mask: UInt): (Bool, UInt) = {
    def h4(b: UInt): (Bool, UInt) = {
      val any = b.orR
      val idx = Cat(b(3) || b(2), b(3) || (!b(2) && b(1)))
      (any, idx)
    }
    val g    = (0 until 4).map(k => h4(mask(4 * k + 3, 4 * k)))
    val any  = g.map(_._1).reduce(_ || _)
    val gidx = Cat(
      g(3)._1 || g(2)._1,
      g(3)._1 || (!g(2)._1 && g(1)._1),
    )
    val lo = VecInit(g.map(_._2))(gidx)
    (any, Cat(gidx, lo))
  }

  def mux4x(d: Seq[UInt], sel: UInt): UInt = {
    val lo = Mux(sel(0), d(1), d(0))
    val hi = Mux(sel(0), d(3), d(2))
    Mux(sel(1), hi, lo)
  }

  def storeByte(sel: UInt, bi: Int): UInt = {
    val groups = (0 until 4).map(k =>
      mux4x(
        (0 until 4).map(j =>
          io.storeView(4 * k + j).result(8 * bi + 7, 8 * bi),
        ),
        sel(1, 0),
      ),
    )
    mux4x(groups, sel(3, 2))
  }

  // Forwarding data scan over completed stores in ROB order, driven from the
  // registered load being processed this cycle.
  val procLoadDist = (procIdx - io.head)(RobConfig.IdxWidth - 1, 0)
  val procHitP     = Wire(Vec(RobConfig.Depth, Bool()))
  val procAddrEq   = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    val st         = io.storeView(i)
    val olderDelta = (procIdx - i.U)(RobConfig.IdxWidth - 1, 0)
    procAddrEq(i) := eqWord30(st.targetAddr(31, 2), procWordAddr(31, 2))
    procHitP(i)   := st.valid && olderDelta =/= 0.U &&
      olderDelta <= procLoadDist && procAddrEq(i)
  }
  val procFwdBits  = Wire(Vec(4, Bool()))
  val procFwdBytes = Wire(Vec(4, UInt(8.W)))
  val belowLoad    = Mux(bpValid, bpBelow, memBelow)
  for (bi <- 0 until 4) {
    val hitMask = VecInit(
      (0 until RobConfig.Depth).map(i =>
        procHitP(i) && io.storeView(i).stStrb(bi),
      ),
    ).asUInt
    val lowHits            = hitMask & belowLoad
    val highHits           = hitMask & ~belowLoad
    val (lowAny, lowIdx)   = highest16(lowHits)
    val (highAny, highIdx) = highest16(highHits)
    val selIdx             = Mux(lowAny, lowIdx, highIdx)
    procFwdBits(bi)  := lowAny || highAny
    procFwdBytes(bi) := storeByte(selIdx, bi)
  }
  val procFwdData =
    Cat(procFwdBytes(3), procFwdBytes(2), procFwdBytes(1), procFwdBytes(0))
  val procFwdMask =
    Cat(procFwdBits(3), procFwdBits(2), procFwdBits(1), procFwdBits(0))

  val respBytes = Wire(Vec(4, UInt(8.W)))
  for (bi <- 0 until 4) {
    respBytes(bi) := Mux(
      procFwdBits(bi),
      procFwdBytes(bi),
      io.dmem.resp.bits.rdata(8 * bi + 7, 8 * bi),
    )
  }
  val respMerged = Cat(respBytes(3), respBytes(2), respBytes(1), respBytes(0))

  def extractLoad(merged: UInt, eff: UInt, funct3: UInt): UInt = {
    val shifted = merged >> Cat(eff(1, 0), 0.U(3.W))
    val loaded  = WireDefault(shifted)
    switch(funct3) {
      is("b000".U)(loaded := Cat(Fill(24, shifted(7)), shifted(7, 0)))
      is("b001".U)(loaded := Cat(Fill(16, shifted(15)), shifted(15, 0)))
      is("b010".U)(loaded := shifted)
      is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
      is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
    }
    loaded
  }

  val procExc    = procBusRaw && io.dmem.resp.bits.fault
  val bpLoaded   = extractLoad(procFwdData, bpEffAddr, bpFunct3)
  val busLoaded  = extractLoad(respMerged, memEffAddr, memFunct3)
  val procLoaded = Mux(bpValid, bpLoaded, busLoaded)

  io.comp             := comp
  io.sync             := sync
  io.loadWakeBpValid  := bpValid
  io.loadWakeBpIdx    := bpIdx
  io.loadWakeMemValid := !bpValid && busRespValid && !io.dmem.resp.bits.fault
  io.loadWakeMemIdx   := memIdx
  io.loadDoneValid    := ldDoneValid && !ldDoneExc
  io.loadDoneIdx      := ldDoneIdx
  io.loadDoneResult   := ldDoneResult
  io.startValid       := false.B
  io.startIdx         := io.reqIdx

  io.memIdle            := stIdle
  io.memBusy            := !stIdle
  io.loadRespTake       := loadRespTake
  io.loadCompleteNext   := loadCompleteNext
  io.storeRespHandshake := storeRespHandshake
  io.storeRetire        := storeRetire
  io.storeFault         := storeFault
  io.storeIdx           := memIdx
  io.loadFull           := lqFull

  io.dmem.req.valid      := stLoadReq || stStoReq || directReq
  io.dmem.req.bits.write :=
    Mux(directReq, idleStoreReq, stStoReq)
  io.dmem.req.bits.addr :=
    Mux(directReq, directAddr, reqAddrReg)
  io.dmem.req.bits.wdata :=
    Mux(directReq, io.headStore.result, reqDataReg)
  io.dmem.req.bits.wstrb :=
    Mux(directReq, io.headStore.stStrb, reqStrbReg)
  io.dmem.resp.ready :=
    Mux(
      stStoRsp,
      true.B,
      stLoadRsp && !bpValid && !io.branchFlush,
    )

  // Keep idle-cycle metadata muxes independent of the late load-miss
  // decision; the selected values are unused unless a request actually starts.
  val nextMemIdx = Mux(
    storeCommitStart,
    io.head,
    Mux(!lqEmpty, qHead.idx, io.reqIdx),
  )
  val nextReqAddr = Mux(
    storeCommitStart,
    io.headStore.targetAddr,
    Mux(!lqEmpty, qHead.addr, loadWordAddr),
  )
  val nextMemEffAddr = Mux(!lqEmpty, qHead.eff, loadAddr)
  val nextMemNextPc  = Mux(!lqEmpty, qHead.nextPc, e0.pc + e0.len)
  val nextMemFunct3  = Mux(!lqEmpty, qHead.funct3, e0.funct3)

  val reqReady          = io.dmem.req.ready
  val startStore        = stIdle && storeCommitStart
  val idleLoadSlot      = stIdle && !storeCommitStart
  val startLoadNoMiss   = idleLoadSlot && !lqEmpty
  val loadOrReqNoMiss   = startLoadNoMiss || stLoadReq
  val missAllowed       = !io.trapValid && idleLoadSlot && lqEmpty
  val nextLoadReqNoMiss =
    !io.trapValid && !reqReady && loadOrReqNoMiss
  val missReqEarly = !io.trapValid && !reqReady && idleLoadSlot && lqEmpty
  val nextLoadReq  = nextLoadReqNoMiss ||
    (missReqEarly && loadStart && missCond)
  val nextLoadRspNoMiss = !io.trapValid &&
    ((reqReady && loadOrReqNoMiss) || (stLoadRsp && !loadRespTake))
  val missRspEarly = !io.trapValid && reqReady && idleLoadSlot && lqEmpty
  val nextLoadRsp  = nextLoadRspNoMiss ||
    (missRspEarly && loadStart && missCond)
  val nextIdleNoMiss = io.trapValid ||
    (stIdle && !startStore && !startLoadNoMiss) ||
    (stLoadRsp && loadRespTake) || (stStoRsp && respDone)
  val nextIdle   = nextIdleNoMiss && !(missAllowed && loadStart && missCond)
  val storeOrReq = startStore || stStoReq
  val nextStoReq = !io.trapValid && !reqReady && storeOrReq
  val nextStoRsp = !io.trapValid &&
    ((reqReady && storeOrReq) || (stStoRsp && !respDone))
  when(!io.trapValid && stIdle) {
    memIdx     := nextMemIdx
    memIdxOh   := UIntToOH(nextMemIdx, RobConfig.Depth)
    memBelow   := UIntToOH(nextMemIdx, RobConfig.Depth) - 1.U
    reqAddrReg := nextReqAddr
    memEffAddr := nextMemEffAddr
    memNextPc  := nextMemNextPc
    memFunct3  := nextMemFunct3
    when(storeCommitStart) {
      reqDataReg := io.headStore.result
      reqStrbReg := io.headStore.stStrb
    }
  }
  stIdle    := nextIdle
  stLoadReq := nextLoadReq
  stLoadRsp := nextLoadRsp
  stStoReq  := nextStoReq
  stStoRsp  := nextStoRsp

  // Completion register update. The payload registers are free-running while
  // !trap; ldDoneValid qualifies when the captured completion is consumed.
  when(io.trapValid) {
    ldDoneValid := false.B
    ldDoneOh    := 0.U
    bpValid     := false.B
  }.otherwise {
    ldDoneValid  := procActual
    ldDoneExc    := procExc
    ldDoneIdx    := procIdx
    ldDoneOh     := Mux(procExc, 0.U(RobConfig.Depth.W), procIdxOh)
    ldDoneNextPc := procNextPc
    ldDoneTval   := procEff
    ldDoneResult := procLoaded

    bpValid := loadBypassStart
    when(loadStart) {
      bpIdx     := io.reqIdx
      bpIdxOh   := UIntToOH(io.reqIdx, RobConfig.Depth)
      bpBelow   := UIntToOH(io.reqIdx, RobConfig.Depth) - 1.U
      bpEffAddr := loadAddr
      bpFunct3  := e0.funct3
      bpNextPc  := e0.pc + e0.len
    }
  }

  // LQ management. Writing the tail slot on every aligned load start avoids
  // waiting for the late bypass/miss decision on the wide entry registers;
  // only the wrapped pointers advance when the load is actually queued/popped.
  val tailInc       = (lqTailPtr + 1.U)(2, 0)
  val tailBase      = Mux(io.trapValid, 0.U, lqTailPtr)
  val lqTailAdvance =
    !io.trapValid && loadMissStart && !directLoadSlot
  val lqTailNext = Mux(lqTailAdvance, tailInc, tailBase)
  val headBase   = Mux(io.trapValid, 0.U, lqHeadPtr)
  val headInc    = Mux(io.trapValid, 0.U, (lqHeadPtr + 1.U)(2, 0))
  val lqHeadNext = Mux(lqPop, headInc, headBase)
  when(lqSlotWrite) {
    lqEntries(lqTail) := lqPushEntry
  }
  lqTailPtr := lqTailNext
  lqHeadPtr := lqHeadNext

  // Completion output from the registered load-completion slot.
  when(ldDoneValid) {
    comp.valid  := true.B
    comp.idx    := ldDoneIdx
    comp.nextPc := ldDoneNextPc
    when(ldDoneExc) {
      comp.result := ldDoneTval
      comp.exc    := true.B
      comp.cause  := TrapCause.LoadAccessFault.U
      comp.tval   := ldDoneTval
    }.otherwise {
      comp.result := ldDoneResult
    }
  }
}
