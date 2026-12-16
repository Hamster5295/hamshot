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
  val idx     = UInt(RobConfig.IdxWidth.W)
  val addr    = UInt(32.W)
  val eff     = UInt(32.W)
  val fwdData = UInt(32.W)
  val fwdMask = UInt(4.W)
  val nextPc  = UInt(32.W)
  val funct3  = UInt(3.W)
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

  val comp       = Output(new Completion)
  val sync       = Output(new LsuSync)
  val bypassHit  = Output(Bool())
  val bypassData = Output(UInt(32.W))
  val lateValid  = Output(Bool())
  val lateIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val lateData   = Output(UInt(32.W))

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
  * Load/store unit: address and alignment checks, store data formatting,
  * store-to-load forwarding scan, data-port state machine and load response
  * assembly. It returns a single slot completion for memory operations.
  */
class Lsu(implicit p: HamshotParameter) extends Module {
  val io = IO(new LsuIO)

  val memIdle     = 0.U(3.W)
  val memLoadReq  = 1.U(3.W)
  val memLoadRsp  = 2.U(3.W)
  val memStoReq   = 3.U(3.W)
  val memStoRsp   = 4.U(3.W)
  val memDrain    = 5.U(3.W)
  val memState    = RegInit(memIdle)
  val memIdx      = RegInit(0.U(RobConfig.IdxWidth.W))
  val memEffAddr  = RegInit(0.U(32.W))
  val memNextPc   = RegInit(0.U(32.W))
  val memFunct3   = RegInit(0.U(3.W))
  val reqAddrReg  = RegInit(0.U(32.W))
  val reqDataReg  = RegInit(0.U(32.W))
  val reqStrbReg  = RegInit(0.U(4.W))
  val reqValidOut = RegInit(false.B)
  val reqWriteOut = RegInit(false.B)
  val memFwdData  = RegInit(0.U(32.W))
  val memFwdMask  = RegInit(0.U(4.W))

  val lqDepth   = 4
  val lqEntries = RegInit(
    VecInit(Seq.fill(lqDepth)(0.U.asTypeOf(new LoadQueueEntry))),
  )
  val lqHead  = RegInit(0.U(2.W))
  val lqTail  = RegInit(0.U(2.W))
  val lqCount = RegInit(0.U(3.W))
  val lqEmpty = lqCount === 0.U
  val lqFull  = lqCount === lqDepth.U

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

  // Forwarding scan runs in physical ROB order: every lane has a fixed index,
  // so no ROB-entry variable-index mux is needed. Entry age is compared
  // against the load's age distance from head, then four 1-bit match masks are
  // rotated into age order and priority-encoded from the newest end.
  def rotRightConst(m: UInt, amt: Int): UInt =
    if (amt == 0) m
    else Cat(m(amt - 1, 0), m(RobConfig.Depth - 1, amt))

  def ageRotate(m: UInt): UInt = {
    var x = m
    for (b <- 0 until log2Ceil(RobConfig.Depth)) {
      val amt = 1 << b
      x = Mux(io.head(b), rotRightConst(x, amt), x)
    }
    x
  }

  val loadWordAddr = Cat(loadAddr(31, 2), 0.U(2.W))
  val loadDist     = (io.reqIdx - io.head)(RobConfig.IdxWidth - 1, 0)
  val fwdBytes     = Wire(Vec(4, UInt(8.W)))
  val fwdBits      = Wire(Vec(4, Bool()))
  val byteMatchP   = Wire(Vec(4, Vec(RobConfig.Depth, Bool())))
  for (i <- 0 until RobConfig.Depth) {
    val st   = io.storeView(i)
    val dist = (i.U(RobConfig.IdxWidth.W) - io.head)(
      RobConfig.IdxWidth - 1,
      0,
    )
    val hit = st.valid && dist < loadDist && st.targetAddr === loadWordAddr
    for (bi <- 0 until 4) {
      byteMatchP(bi)(i) := hit && st.stStrb(bi)
    }
  }
  for (bi <- 0 until 4) {
    val matchP   = byteMatchP(bi).asUInt
    val matchAge = ageRotate(matchP)
    val newest   = PriorityEncoder(Reverse(matchAge))
    val phys     = wrapAdd(
      io.head,
      (RobConfig.Depth - 1).U(RobConfig.IdxWidth.W) - newest,
      RobConfig.IdxWidth,
    )
    val byteLane = VecInit(
      (0 until RobConfig.Depth).map(i =>
        io.storeView(i).result(8 * bi + 7, 8 * bi),
      ),
    )
    fwdBits(bi)  := matchP.orR
    fwdBytes(bi) := byteLane(phys)
  }
  val fwdData = Cat(fwdBytes(3), fwdBytes(2), fwdBytes(1), fwdBytes(0))
  val fwdMask = Cat(fwdBits(3), fwdBits(2), fwdBits(1), fwdBits(0))

  val isLoad    = e0.opClass === OpClass.load
  val isStore   = e0.opClass === OpClass.store
  val loadStart = io.reqValid && isLoad && loadAligned
  val loadMisal = io.reqValid && isLoad && !loadAligned

  val loadNeedMask = WireDefault("b1111".U(4.W))
  switch(e0.funct3) {
    is("b000".U)(loadNeedMask := ("b0001".U(4.W) << loadAddr(1, 0)))
    is("b001".U)(loadNeedMask := ("b0011".U(4.W) << loadAddr(1, 0)))
  }
  val loadFwdCovered = (fwdMask & loadNeedMask) === loadNeedMask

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

  val loadBypassStart = loadStart && loadFwdCovered
  val loadMissStart   = loadStart && !loadFwdCovered
  val storeExecStart  = io.reqValid && isStore && storeAligned
  val storeMisal      = io.reqValid && isStore && !storeAligned

  val loadRespTake =
    memState === memLoadRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRespHandshake =
    memState === memStoRsp && io.dmem.resp.valid && !io.branchFlush
  val storeRetire =
    storeRespHandshake && !io.dmem.resp.bits.fault && !io.trapValid
  val storeFault =
    storeRespHandshake && io.dmem.resp.bits.fault

  headStoreReadyReg := headStoreReadyComb && !storeRetire && !io.trapValid

  val storeCommitStart =
    headStoreReady && memState === memIdle && !io.trapValid && !io.branchFlush

  val respDone = io.dmem.resp.valid && !io.branchFlush
  val qHead    = lqEntries(lqHead)

  val idleStoreReq      = memState === memIdle && storeCommitStart
  val idleQueuedLoadReq = memState === memIdle && !storeCommitStart &&
    !lqEmpty && !io.trapValid
  val idleDirectLoadReq = memState === memIdle && !storeCommitStart &&
    lqEmpty && !io.trapValid && loadMissStart
  val directReq =
    idleStoreReq || idleQueuedLoadReq || idleDirectLoadReq
  val directAddr = Mux(
    idleStoreReq,
    io.headStore.targetAddr,
    Mux(idleQueuedLoadReq, qHead.addr, Cat(loadAddr(31, 2), 0.U(2.W))),
  )

  val lqPush           = loadMissStart && !idleDirectLoadReq && !io.trapValid
  val lqPop            = idleQueuedLoadReq
  val loadCompleteNext = idleDirectLoadReq && io.dmem.req.ready

  val lqPushEntry = Wire(new LoadQueueEntry)
  lqPushEntry.idx     := io.reqIdx
  lqPushEntry.addr    := Cat(loadAddr(31, 2), 0.U(2.W))
  lqPushEntry.eff     := loadAddr
  lqPushEntry.fwdData := fwdData
  lqPushEntry.fwdMask := fwdMask
  lqPushEntry.nextPc  := e0.pc + e0.len
  lqPushEntry.funct3  := e0.funct3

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
    sync.nextPc := e0.pc + e0.len
    sync.store  := true.B
    sync.stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    sync.stData := storeData
    sync.stStrb := storeStrb
    sync.stEff  := storeAddr
  }

  val respBytes = Wire(Vec(4, UInt(8.W)))
  for (bi <- 0 until 4) {
    respBytes(bi) := Mux(
      memFwdMask(bi),
      memFwdData(8 * bi + 7, 8 * bi),
      io.dmem.resp.bits.rdata(8 * bi + 7, 8 * bi),
    )
  }
  val respMerged =
    Cat(respBytes(3), respBytes(2), respBytes(1), respBytes(0))
  val respLoaded = extractLoad(respMerged, memEffAddr, memFunct3)

  when(loadRespTake) {
    comp.valid  := true.B
    comp.idx    := memIdx
    comp.nextPc := memNextPc
    when(io.dmem.resp.bits.fault) {
      comp.exc   := true.B
      comp.cause := TrapCause.LoadAccessFault.U
      comp.tval  := memEffAddr
    }.otherwise {
      comp.result := respLoaded
    }
  }

  val bypassValue =
    extractLoad(fwdData, loadAddr, e0.funct3)

  io.comp       := comp
  io.sync       := sync
  io.bypassHit  := loadBypassStart
  io.bypassData := bypassValue
  io.lateValid  :=
    memState === memLoadRsp && io.dmem.resp.valid &&
      !io.dmem.resp.bits.fault
  io.lateIdx    := memIdx
  io.lateData   := respLoaded
  io.startValid := loadMissStart
  io.startIdx   := io.reqIdx

  io.memIdle            := memState === memIdle
  io.memBusy            := memState =/= memIdle
  io.loadRespTake       := loadRespTake
  io.loadCompleteNext   := loadCompleteNext
  io.storeRespHandshake := storeRespHandshake
  io.storeRetire        := storeRetire
  io.storeFault         := storeFault
  io.storeIdx           := memIdx
  io.loadFull           := lqFull

  io.dmem.req.valid      := reqValidOut || directReq
  io.dmem.req.bits.write :=
    Mux(directReq, idleStoreReq, reqWriteOut)
  io.dmem.req.bits.addr :=
    Mux(directReq, directAddr, reqAddrReg)
  io.dmem.req.bits.wdata :=
    Mux(directReq, io.headStore.result, reqDataReg)
  io.dmem.req.bits.wstrb :=
    Mux(directReq, io.headStore.stStrb, reqStrbReg)
  io.dmem.resp.ready := memState === memDrain ||
    ((memState === memLoadRsp || memState === memStoRsp) && !io.branchFlush)

  val nextMemState = WireDefault(memState)
  // Responses are untagged. A killed load, even one accepted on the trap
  // edge, must drain before a new load or head store can use the port.
  when(memState === memDrain) {
    when(io.dmem.resp.fire) {
      nextMemState := memIdle
    }
  }.elsewhen(io.trapValid) {
    val pendingLoad = (memState === memLoadReq && io.dmem.req.fire) ||
      (memState === memLoadRsp && !io.dmem.resp.fire)
    nextMemState := Mux(pendingLoad, memDrain, memIdle)
  }.otherwise {
    when(memState === memIdle) {
      when(storeCommitStart) {
        memIdx       := io.head
        reqAddrReg   := io.headStore.targetAddr
        reqDataReg   := io.headStore.result
        reqStrbReg   := io.headStore.stStrb
        nextMemState := Mux(io.dmem.req.ready, memStoRsp, memStoReq)
      }.elsewhen(!lqEmpty) {
        memIdx       := qHead.idx
        memEffAddr   := qHead.eff
        memNextPc    := qHead.nextPc
        memFunct3    := qHead.funct3
        reqAddrReg   := qHead.addr
        memFwdData   := qHead.fwdData
        memFwdMask   := qHead.fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }.elsewhen(loadMissStart) {
        memIdx       := io.reqIdx
        memEffAddr   := loadAddr
        memNextPc    := e0.pc + e0.len
        memFunct3    := e0.funct3
        reqAddrReg   := Cat(loadAddr(31, 2), 0.U(2.W))
        memFwdData   := fwdData
        memFwdMask   := fwdMask
        nextMemState := Mux(io.dmem.req.ready, memLoadRsp, memLoadReq)
      }
    }.elsewhen(memState === memLoadReq) {
      when(io.dmem.req.ready) {
        nextMemState := memLoadRsp
      }
    }.elsewhen(memState === memLoadRsp) {
      when(respDone) {
        nextMemState := memIdle
      }
    }.elsewhen(memState === memStoReq) {
      when(io.dmem.req.ready) {
        nextMemState := memStoRsp
      }
    }.elsewhen(memState === memStoRsp) {
      when(respDone) {
        nextMemState := memIdle
      }
    }
  }
  memState    := nextMemState
  reqValidOut := nextMemState === memLoadReq || nextMemState === memStoReq
  reqWriteOut := nextMemState === memStoReq

  when(io.trapValid) {
    lqHead  := 0.U
    lqTail  := 0.U
    lqCount := 0.U
  }.otherwise {
    when(lqPush) {
      lqEntries(lqTail) := lqPushEntry
      lqTail            := (lqTail + 1.U)(1, 0)
    }
    when(lqPop) {
      lqHead := (lqHead + 1.U)(1, 0)
    }
    lqCount := lqCount + lqPush.asUInt - lqPop.asUInt
  }
}
