package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.CsrFile
import hamshot.core.InterruptInputs
import hamshot.core.exu.Alu
import hamshot.core.exu.Mdu
import hamshot.core.frontend.BpuUpdate
import hamshot.core.frontend.BranchPredictor
import hamshot.core.frontend.Decoder
import hamshot.core.frontend.FetchUnit
import hamshot.core.rob.Completion
import hamshot.core.rob.RatEntry
import hamshot.core.rob.RegFile
import hamshot.core.rob.RobEntry
import hamshot.core.rob.SourceInfo
import hamshot.fpu.FpRegFile
import hamshot.fpu.Fpu
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause
import hamshot.utils.CoreUtils.branchTaken
import hamshot.utils.CoreUtils.wrapAdd

/** Core top-level interface. All memory and interrupt inputs are sampled in the cycle they are high. */
class HamshotCoreIO(implicit p: HamshotParameter) extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
}

/**
  * In-order dual-issue core with a 16-entry reorder buffer and out-of-order issue.
  *
  * Interface contract:
  * - `io.imem` is a 64-bit, ordered, multi-outstanding fetch port. `io.dmem`
  *   is a 32-bit ordered data port. Both use Decoupled request/response channels
  *   with response valid independent of ready.
  * - `io.interrupts` are level-sensitive pending bits, sampled only at an
  *   instruction boundary when the ROB is empty.
  * - When `HamshotParameter.Sim` is true, `io.sim` exposes a single [[SimPort]].
  *   `io.sim.get.trace` is combinational from the current-cycle commit decision
  *   and sampled before the active clock edge. `valid`/`valid1` are single-cycle
  *   pulses; slot 1 never carries a trap.
  * - `io.sim.get.state` reflects architectural state after the most recent edge.
  * - `io.sim.get.stats.branch` and `branchMiss` are single-cycle combinational
  *   pulses aligned with control instruction resolution. When `Sim` is false,
  *   no observation port is generated.
  */
class HamshotCore(implicit p: HamshotParameter) extends Module {
  val io = IO(new HamshotCoreIO)

  val robDepth = 16

  val fetchUnit = Module(new FetchUnit)
  val bpu       = Module(new BranchPredictor)
  val regFile   = Module(new RegFile)
  val decoder0  = Module(new Decoder)
  val decoder1  = Module(new Decoder)
  val alu0      = Module(new Alu)
  val alu1      = Module(new Alu)
  val mdu       = Module(new Mdu)
  val csr       = Module(new CsrFile)
  val fpRegFile = Module(new FpRegFile)
  val fpu       = Module(new Fpu)

  val rob  = RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new RobEntry))))
  val rat  = RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  val frat = RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))

  val head   = RegInit(0.U(4.W))
  val tail   = RegInit(0.U(4.W))
  val count  = RegInit(0.U(5.W))
  val archPc = RegInit(p.ResetValue.U(32.W))

  val serializeActive = RegInit(false.B)
  val serializeId     = RegInit(0.U(4.W))

  val memIdle    = 0.U(3.W)
  val memLoadReq = 1.U(3.W)
  val memLoadRsp = 2.U(3.W)
  val memStoReq  = 3.U(3.W)
  val memStoRsp  = 4.U(3.W)
  val memState   = RegInit(memIdle)
  val memIdx     = RegInit(0.U(4.W))
  val memEffAddr = RegInit(0.U(32.W))

  val mduIdle  = 0.U(2.W)
  val mduReq   = 1.U(2.W)
  val mduRsp   = 2.U(2.W)
  val mduState = RegInit(mduIdle)
  val mduIdx   = RegInit(0.U(4.W))

  val fpuIdle  = 0.U(1.W)
  val fpuBusy  = 1.U(1.W)
  val fpuState = RegInit(fpuIdle)
  val fpuIdx   = RegInit(0.U(4.W))

  // Branch resolution update bus to the branch predictor; sampled on clock edge.
  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))
  bpu.io.query               := fetchUnit.io.bpuQuery
  fetchUnit.io.bpuPrediction := bpu.io.prediction
  bpu.io.update              := bpuUpdate

  val comp = Wire(Vec(3, new Completion))
  for (k <- 0 until 3) {
    comp(k).valid  := false.B
    comp(k).idx    := 0.U
    comp(k).result := 0.U
    comp(k).nextPc := 0.U
    comp(k).exc    := false.B
    comp(k).cause  := 0.U
    comp(k).tval   := 0.U
    comp(k).store  := false.B
    comp(k).stAddr := 0.U
    comp(k).stData := 0.U
    comp(k).stStrb := 0.U
    comp(k).stEff  := 0.U
    comp(k).fflags := 0.U
  }

  val branchFlush       = WireDefault(false.B)
  val branchFlushIdx    = WireDefault(0.U(4.W))
  val branchFlushTarget = WireDefault(0.U(32.W))

  val trapValid     = WireDefault(false.B)
  val trapInterrupt = WireDefault(false.B)
  val trapCause     = WireDefault(0.U(6.W))
  val trapTval      = WireDefault(0.U(32.W))
  val trapEpc       = WireDefault(0.U(32.W))
  val trapInst      = WireDefault(0.U(32.W))

  val csrWriteValid = WireDefault(false.B)
  val csrWriteData  = WireDefault(0.U(32.W))
  val csrReadAddr   = WireDefault(0.U(12.W))
  val mretExec      = WireDefault(false.B)
  val fenceiExec    = WireDefault(false.B)

  val headEntry = rob(head)
  val headNext  = (head + 1.U)(3, 0)
  val tailNext  = (tail + 1.U)(3, 0)

  val headStoreReady = headEntry.valid && headEntry.done && !headEntry.exc &&
    headEntry.info.opClass === OpClass.store

  def isFast(op: OpClass.Type): Bool =
    op === OpClass.alu || op === OpClass.lui || op === OpClass.auipc ||
      op === OpClass.jal || op === OpClass.jalr || op === OpClass.branch

  def isCtrlClass(op: OpClass.Type): Bool =
    op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr

  def executeSlot(
      e:      RobEntry,
      aluRes: UInt,
      taken:  Bool,
  ): (UInt, UInt, Bool) = {
    val result = WireDefault(e.info.imm)
    val nextPc = WireDefault(e.pc + e.len)
    val ctrl   = WireDefault(false.B)
    switch(e.info.opClass) {
      is(OpClass.lui)(result   := e.info.imm)
      is(OpClass.auipc)(result := e.pc + e.info.imm)
      is(OpClass.jal) {
        result := e.pc + e.len
        nextPc := e.pc + e.info.imm
        ctrl   := true.B
      }
      is(OpClass.jalr) {
        result := e.pc + e.len
        nextPc := (e.src1Val + e.info.imm) & "hfffffffe".U
        ctrl   := true.B
      }
      is(OpClass.branch) {
        nextPc := Mux(taken, e.pc + e.info.imm, e.pc + e.len)
        ctrl   := taken
      }
      is(OpClass.alu)(result := aluRes)
    }
    (result, nextPc, ctrl)
  }

  def updatePredictor(e: RobEntry, taken: Bool, nextPc: UInt): Unit =
    when(isCtrlClass(e.info.opClass)) {
      bpuUpdate.valid       := true.B
      bpuUpdate.bits.pc     := e.pc
      bpuUpdate.bits.target := Mux(
        e.info.opClass === OpClass.branch,
        e.pc + e.info.imm,
        nextPc,
      )
      bpuUpdate.bits.taken    := taken
      bpuUpdate.bits.isBranch := e.info.opClass === OpClass.branch
      bpuUpdate.bits.bhtIndex := e.predBhtIndex
      bpuUpdate.bits.isCall   :=
        (e.info.opClass === OpClass.jal || e.info.opClass === OpClass.jalr) &&
          e.info.rd === 1.U
      bpuUpdate.bits.isReturn := e.info.opClass === OpClass.jalr &&
        (e.info.rs1 === 1.U || e.info.rs1 === 5.U)
      bpuUpdate.bits.retAddr := e.pc + e.len
    }

  def sourcesReady(e: RobEntry): Bool =
    (!e.info.useRs1 || e.src1Ready) && (!e.info.useRs2 || e.src2Ready) &&
      (!e.info.useFpRs1 || e.fpSrc1Ready) &&
      (!e.info.useFpRs2 || e.fpSrc2Ready) &&
      (!e.info.useFpRs3 || e.fpSrc3Ready)

  def usesFpState(info: DecodeInfo): Bool =
    info.opClass === OpClass.fp || info.writeFpRd ||
      info.useFpRs1 || info.useFpRs2 || info.useFpRs3

  val loadRespTake = memState === memLoadRsp && io.dmem.resp.valid
  val mduRespTake  = mduState === mduRsp && mdu.io.resp.valid
  val fpuRespTake  = fpuState === fpuBusy && fpu.io.resp.valid
  val asyncResp    = loadRespTake || mduRespTake || fpuRespTake

  val serialAtHead = headEntry.valid && !headEntry.done &&
    !headEntry.exc && (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system)

  csrReadAddr := Mux(
    serialAtHead && headEntry.info.opClass === OpClass.csr,
    headEntry.info.csrAddr,
    0.U,
  )
  csr.io.readAddr := csrReadAddr

  val csrOld = csr.io.readData
  val csrSrc = Mux(
    headEntry.info.funct3(2),
    Cat(0.U(27.W), headEntry.info.rs1),
    headEntry.src1Val,
  )
  val csrOp      = headEntry.info.funct3(1, 0)
  val csrDoWrite = (csrOp === 1.U) || (headEntry.info.rs1 =/= 0.U)
  val csrNew     = MuxLookup(csrOp, csrOld)(
    Seq(
      1.U -> csrSrc,
      2.U -> (csrOld | csrSrc),
      3.U -> (csrOld & ~csrSrc),
    ),
  )
  val csrLegal = csr.io.readValid && (!csrDoWrite || csr.io.readWrite)

  val csrExecNow =
    serialAtHead && headEntry.info.opClass === OpClass.csr &&
      sourcesReady(headEntry) && !asyncResp
  val csrExecOk  = csrExecNow && csrLegal
  val csrExecBad = csrExecNow && !csrLegal
  val sysExecNow =
    serialAtHead && headEntry.info.opClass === OpClass.system && !asyncResp
  val mretNow   = sysExecNow && headEntry.info.systemOp === SystemOp.mret
  val sysNopNow = sysExecNow && !mretNow

  val storeRespHandshake = memState === memStoRsp && io.dmem.resp.valid
  val issueEnable        = !asyncResp && !serialAtHead && !storeRespHandshake

  val ageIdx = Wire(Vec(robDepth, UInt(4.W)))
  for (i <- 0 until robDepth) {
    ageIdx(i) := wrapAdd(head, i.U(4.W), 4)
  }

  val ctrlPrefix         = Wire(Vec(robDepth + 1, Bool()))
  val storePrefix        = Wire(Vec(robDepth + 1, Bool()))
  val storePendingPrefix = Wire(Vec(robDepth + 1, Bool()))
  val serialPrefix       = Wire(Vec(robDepth + 1, Bool()))
  val pendingPrefix      = Wire(Vec(robDepth + 1, Bool()))
  val loadPrefix         = Wire(Vec(robDepth + 1, Bool()))
  ctrlPrefix(0)         := false.B
  storePrefix(0)        := false.B
  storePendingPrefix(0) := false.B
  serialPrefix(0)       := false.B
  pendingPrefix(0)      := false.B
  loadPrefix(0)         := false.B

  val elig = Wire(Vec(robDepth, Bool()))
  for (i <- 0 until robDepth) {
    val e       = rob(ageIdx(i))
    val cls     = e.info.opClass
    val isLoad  = cls === OpClass.load
    val isStore = cls === OpClass.store
    val isMdu   = cls === OpClass.mdu
    val isFp    = cls === OpClass.fp
    ctrlPrefix(i + 1) := ctrlPrefix(i) ||
      (e.valid && !e.done && isCtrlClass(cls))
    storePrefix(i + 1)        := storePrefix(i) || (e.valid && isStore)
    storePendingPrefix(i + 1) := storePendingPrefix(i) ||
      (e.valid && isStore && !e.done)
    serialPrefix(i + 1) := serialPrefix(i) ||
      (e.valid && (e.exc || cls === OpClass.csr || cls === OpClass.system))
    pendingPrefix(i + 1) := pendingPrefix(i) || (e.valid && !e.done)
    loadPrefix(i + 1)    := loadPrefix(i) || (e.valid && !e.done && isLoad)

    val base = e.valid && !e.done && !e.issued && !e.exc && sourcesReady(e)
    val fastAllowed = base && isFast(cls) && !serialPrefix(i)
    val loadAllowed = base && isLoad && !serialPrefix(i) &&
      !ctrlPrefix(i) && !storePendingPrefix(i) && !headStoreReady &&
      memState === memIdle
    val mduAllowed = base && isMdu && !serialPrefix(i) &&
      !ctrlPrefix(i) && !storePrefix(i) && !pendingPrefix(i) &&
      !loadPrefix(i) && mduState === mduIdle
    val fpAllowed = base && isFp && !serialPrefix(i) && !ctrlPrefix(i) &&
      fpuState === fpuIdle
    val otherAllowed = base && !isFast(cls) && !isLoad && !isMdu && !isFp &&
      cls =/= OpClass.csr && cls =/= OpClass.system && !serialPrefix(i)
    elig(i) := fastAllowed || loadAllowed || mduAllowed || fpAllowed ||
      otherAllowed
  }

  val eligMask  = elig.asUInt
  val sel0Valid = issueEnable && eligMask.orR
  val sel0Off   = PriorityEncoder(eligMask)
  val sel0Idx   = wrapAdd(head, sel0Off, 4)
  val e0        = rob(sel0Idx)
  val sel0Fast  = isFast(e0.info.opClass)
  val sel0Ctrl  = isCtrlClass(e0.info.opClass)

  val elig2 = Wire(Vec(robDepth, Bool()))
  for (i <- 0 until robDepth) {
    val e = rob(ageIdx(i))
    elig2(i) := elig(i) && sel0Valid && sel0Fast && !sel0Ctrl &&
      sel0Off =/= i.U(4.W) && isFast(e.info.opClass) &&
      !(e.valid && (e.exc || e.info.opClass === OpClass.csr ||
        e.info.opClass === OpClass.system))
  }
  val sel1Valid = sel0Valid && sel0Fast && !sel0Ctrl && elig2.asUInt.orR
  val sel1Off   = PriorityEncoder(elig2.asUInt)
  val sel1Idx   = wrapAdd(head, sel1Off, 4)
  val e1        = rob(sel1Idx)

  val branchTaken0 =
    branchTaken(e0.info.funct3, alu0.io.equal, alu0.io.lt, alu0.io.ltu)
  val branchTaken1 =
    branchTaken(e1.info.funct3, alu1.io.equal, alu1.io.lt, alu1.io.ltu)

  alu0.io.op := e0.info.aluOp
  alu0.io.a  := e0.src1Val
  alu0.io.b  := Mux(e0.info.useImm, e0.info.imm, e0.src2Val)
  alu1.io.op := e1.info.aluOp
  alu1.io.a  := e1.src1Val
  alu1.io.b  := Mux(e1.info.useImm, e1.info.imm, e1.src2Val)

  val (result0, nextPc0, ctrl0) =
    executeSlot(e0, alu0.io.result, branchTaken0)
  val (result1, nextPc1, ctrl1) =
    executeSlot(e1, alu1.io.result, branchTaken1)

  val fast0Valid = sel0Valid && sel0Fast
  val fast1Valid = sel1Valid
  val s0Load     = sel0Valid && e0.info.opClass === OpClass.load
  val s0Store    = sel0Valid && e0.info.opClass === OpClass.store
  val s0Mdu      = sel0Valid && e0.info.opClass === OpClass.mdu

  val mispredict0 = fast0Valid && isCtrlClass(e0.info.opClass) &&
    (ctrl0 =/= e0.predTaken || (ctrl0 && nextPc0 =/= e0.predTarget))
  val mispredict1 = fast1Valid && isCtrlClass(e1.info.opClass) &&
    (ctrl1 =/= e1.predTaken || (ctrl1 && nextPc1 =/= e1.predTarget))

  val loadAddr    = e0.src1Val + e0.info.imm
  val loadAligned = WireDefault(true.B)
  switch(e0.info.funct3) {
    is("b001".U)(loadAligned := loadAddr(0) === 0.U)
    is("b101".U)(loadAligned := loadAddr(0) === 0.U)
    is("b010".U)(loadAligned := loadAddr(1, 0) === 0.U)
  }

  val storeAddr    = e0.src1Val + e0.info.imm
  val storeAligned = WireDefault(true.B)
  val storeStrb    = WireDefault("b0001".U(4.W))
  switch(e0.info.funct3) {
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
  val storeDataRaw     = Mux(e0.info.useFpRs2, e0.fpSrc2Val, e0.src2Val)
  val storeDataShifted = storeDataRaw << Cat(storeAddr(1, 0), 0.U(3.W))
  val storeData        = storeDataShifted(31, 0)

  val loadWordAddr = Cat(loadAddr(31, 2), 0.U(2.W))
  val loadDist     = (sel0Idx - head)(3, 0)
  val fwdBytes     = Wire(Vec(4, UInt(8.W)))
  val fwdBits      = Wire(Vec(4, Bool()))
  for (bi <- 0 until 4) {
    fwdBytes(bi) := 0.U
    fwdBits(bi)  := false.B
  }
  for (i <- 0 until robDepth) {
    val idx   = wrapAdd(head, i.U(4.W), 4)
    val st    = rob(idx)
    val older = i.U(4.W) < loadDist && st.valid && st.done &&
      st.info.opClass === OpClass.store && st.stAddr === loadWordAddr
    for (bi <- 0 until 4) {
      when(older && st.stStrb(bi)) {
        fwdBits(bi)  := true.B
        fwdBytes(bi) := st.stData(8 * bi + 7, 8 * bi)
      }
    }
  }
  val fwdData = Cat(fwdBytes(3), fwdBytes(2), fwdBytes(1), fwdBytes(0))
  val fwdMask = Cat(fwdBits(3), fwdBits(2), fwdBits(1), fwdBits(0))

  val loadStart      = s0Load && loadAligned
  val loadMisal      = s0Load && !loadAligned
  val storeExecStart = s0Store && storeAligned
  val storeMisal     = s0Store && !storeAligned
  val mduStart       = s0Mdu
  val s0Fp           = sel0Valid && e0.info.opClass === OpClass.fp

  val fpRmResolved =
    Mux(e0.info.rm === 7.U, csr.io.frm, e0.info.rm)
  val fpStart = s0Fp && fpuState === fpuIdle
  fpu.io.req.valid     := fpStart
  fpu.io.req.bits.op   := e0.info.fpOp
  fpu.io.req.bits.src1 := Mux(e0.info.useRs1, e0.src1Val, e0.fpSrc1Val)
  fpu.io.req.bits.src2 := e0.fpSrc2Val
  fpu.io.req.bits.src3 := e0.fpSrc3Val
  fpu.io.req.bits.rm   := fpRmResolved
  fpu.io.resp.ready    := fpuState === fpuBusy
  fpu.io.flush         := trapValid
  val fpuReqFire = fpu.io.req.valid && fpu.io.req.ready

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := sel0Idx
    comp(0).result := result0
    comp(0).nextPc := nextPc0
    when(mispredict0) {
      branchFlush       := true.B
      branchFlushIdx    := sel0Idx
      branchFlushTarget := nextPc0
    }
    updatePredictor(e0, ctrl0, nextPc0)
  }
  when(fast1Valid) {
    comp(1).valid  := true.B
    comp(1).idx    := sel1Idx
    comp(1).result := result1
    comp(1).nextPc := nextPc1
    when(mispredict1) {
      branchFlush       := true.B
      branchFlushIdx    := sel1Idx
      branchFlushTarget := nextPc1
    }
    updatePredictor(e1, ctrl1, nextPc1)
  }
  when(loadMisal) {
    comp(0).valid := true.B
    comp(0).idx   := sel0Idx
    comp(0).exc   := true.B
    comp(0).cause := TrapCause.LoadAddressMisaligned.U
    comp(0).tval  := loadAddr
  }
  when(storeMisal) {
    comp(0).valid := true.B
    comp(0).idx   := sel0Idx
    comp(0).exc   := true.B
    comp(0).cause := TrapCause.StoreAddressMisaligned.U
    comp(0).tval  := storeAddr
  }
  when(storeExecStart) {
    comp(0).valid  := true.B
    comp(0).idx    := sel0Idx
    comp(0).nextPc := e0.pc + e0.len
    comp(0).store  := true.B
    comp(0).stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    comp(0).stData := storeData
    comp(0).stStrb := storeStrb
    comp(0).stEff  := storeAddr
  }

  when(loadRespTake) {
    val reqEntry    = rob(memIdx)
    val mergedBytes = Wire(Vec(4, UInt(8.W)))
    for (bi <- 0 until 4) {
      mergedBytes(bi) := Mux(
        reqEntry.fwdMask(bi),
        reqEntry.fwdData(8 * bi + 7, 8 * bi),
        io.dmem.resp.bits.rdata(8 * bi + 7, 8 * bi),
      )
    }
    val merged =
      Cat(mergedBytes(3), mergedBytes(2), mergedBytes(1), mergedBytes(0))
    val shifted = merged >> Cat(memEffAddr(1, 0), 0.U(3.W))
    val loaded  = WireDefault(shifted)
    switch(reqEntry.info.funct3) {
      is("b000".U)(loaded := Cat(Fill(24, shifted(7)), shifted(7, 0)))
      is("b001".U)(loaded := Cat(Fill(16, shifted(15)), shifted(15, 0)))
      is("b010".U)(loaded := shifted)
      is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
      is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
    }
    comp(0).valid  := true.B
    comp(0).idx    := memIdx
    comp(0).nextPc := reqEntry.pc + reqEntry.len
    when(io.dmem.resp.bits.fault) {
      comp(0).exc   := true.B
      comp(0).cause := TrapCause.LoadAccessFault.U
      comp(0).tval  := memEffAddr
    }.otherwise {
      comp(0).result := loaded
    }
  }

  when(mduRespTake) {
    val reqEntry = rob(mduIdx)
    comp(1).valid  := true.B
    comp(1).idx    := mduIdx
    comp(1).result := mdu.io.resp.bits.result
    comp(1).nextPc := reqEntry.pc + reqEntry.len
  }

  when(fpuRespTake) {
    val reqEntry = rob(fpuIdx)
    comp(2).valid  := true.B
    comp(2).idx    := fpuIdx
    comp(2).result := fpu.io.resp.bits.result
    comp(2).nextPc := reqEntry.pc + reqEntry.len
    comp(2).fflags := fpu.io.resp.bits.fflags
  }

  when(csrExecOk) {
    comp(0).valid  := true.B
    comp(0).idx    := head
    comp(0).result := csrOld
    comp(0).nextPc := headEntry.pc + headEntry.len
    csrWriteValid  := csrDoWrite
    csrWriteData   := csrNew
  }
  when(csrExecBad) {
    comp(0).valid := true.B
    comp(0).idx   := head
    comp(0).exc   := true.B
    comp(0).cause := TrapCause.IllegalInstruction.U
    comp(0).tval  := headEntry.raw
  }
  when(mretNow) {
    comp(0).valid  := true.B
    comp(0).idx    := head
    comp(0).nextPc := csr.io.mretPc
    mretExec       := true.B
  }
  when(sysNopNow) {
    comp(0).valid  := true.B
    comp(0).idx    := head
    comp(0).nextPc := headEntry.pc + headEntry.len
    when(headEntry.info.systemOp === SystemOp.fencei) {
      fenceiExec := true.B
    }
  }

  csr.io.write.valid         := csrWriteValid && !trapValid
  csr.io.write.bits.addr     := headEntry.info.csrAddr
  csr.io.write.bits.data     := csrWriteData
  csr.io.mret                := mretExec && !trapValid
  csr.io.interrupts.software := io.interrupts.software
  csr.io.interrupts.timer    := io.interrupts.timer
  csr.io.interrupts.external := io.interrupts.external

  mdu.io.req.valid   := false.B
  mdu.io.req.bits.op := 0.U
  mdu.io.req.bits.a  := 0.U
  mdu.io.req.bits.b  := 0.U
  mdu.io.resp.ready  := false.B
  when(mduState === mduReq) {
    val reqEntry = rob(mduIdx)
    mdu.io.req.valid   := true.B
    mdu.io.req.bits.op := reqEntry.info.funct3
    mdu.io.req.bits.a  := reqEntry.src1Val
    mdu.io.req.bits.b  := reqEntry.src2Val
  }.elsewhen(mduState === mduRsp) {
    mdu.io.resp.ready := true.B
  }

  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := false.B
  io.dmem.req.bits.addr  := 0.U
  io.dmem.req.bits.wdata := 0.U
  io.dmem.req.bits.wstrb := 0.U
  io.dmem.resp.ready     := false.B

  when(memState === memLoadReq) {
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := false.B
    io.dmem.req.bits.addr  := Cat(memEffAddr(31, 2), 0.U(2.W))
  }.elsewhen(memState === memLoadRsp) {
    io.dmem.resp.ready := true.B
  }.elsewhen(memState === memStoReq) {
    val st = rob(memIdx)
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := true.B
    io.dmem.req.bits.addr  := st.stAddr
    io.dmem.req.bits.wdata := st.stData
    io.dmem.req.bits.wstrb := st.stStrb
  }.elsewhen(memState === memStoRsp) {
    io.dmem.resp.ready := true.B
  }

  // --- commit and trap combinational logic ---
  val headValid = headEntry.valid
  val headExc   = headValid && headEntry.exc

  val storeFaultTrap =
    memState === memStoRsp && io.dmem.resp.valid && io.dmem.resp.bits.fault &&
      !headExc
  val irqTake =
    csr.io.irq.valid && count === 0.U && !headExc && !branchFlush

  when(headExc) {
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := headEntry.cause
    trapTval      := headEntry.tval
    trapEpc       := headEntry.pc
    trapInst      := headEntry.raw
  }.elsewhen(storeFaultTrap) {
    val st = rob(memIdx)
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := TrapCause.StoreAccessFault.U
    trapTval      := st.stEffAddr
    trapEpc       := st.pc
    trapInst      := st.raw
  }.elsewhen(irqTake) {
    trapValid     := true.B
    trapInterrupt := true.B
    trapCause     := csr.io.irq.bits
    trapTval      := 0.U
    trapEpc       := archPc
    trapInst      := 0.U
  }

  csr.io.trap.valid          := trapValid
  csr.io.trap.bits.interrupt := trapInterrupt
  csr.io.trap.bits.cause     := trapCause
  csr.io.trap.bits.tval      := trapTval
  csr.io.trap.bits.pc        := trapEpc

  val normalCommitBase =
    headValid && headEntry.done && !headEntry.exc &&
      headEntry.info.opClass =/= OpClass.store &&
      !trapValid && !branchFlush
  val canCommit0 = normalCommitBase
  val eHead1     = rob(headNext)
  val canCommit1 =
    canCommit0 && count > 1.U && eHead1.valid && eHead1.done && !eHead1.exc &&
      eHead1.info.opClass =/= OpClass.store

  val storeCommitStart =
    headStoreReady && memState === memIdle && !trapValid && !branchFlush

  val storeRetire =
    memState === memStoRsp && io.dmem.resp.valid && !io.dmem.resp.bits.fault &&
      !trapValid

  val normalCommitCount =
    Cat(0.U(1.W), canCommit0.asUInt) + Cat(0.U(1.W), canCommit1.asUInt)
  val commitCount = normalCommitCount + Cat(0.U(1.W), storeRetire.asUInt)

  csr.io.instRetire := commitCount

  val fpCommit0     = canCommit0 && usesFpState(headEntry.info)
  val fpCommit1     = canCommit1 && usesFpState(eHead1.info)
  val fpStoreCommit = storeRetire && usesFpState(rob(memIdx).info)
  csr.io.fpDirty := fpCommit0 || fpCommit1 || fpStoreCommit
  val fpFlagsValid0 = canCommit0 && headEntry.info.opClass === OpClass.fp
  val fpFlagsValid1 = canCommit1 && eHead1.info.opClass === OpClass.fp
  csr.io.fpFlags.valid := fpFlagsValid0 || fpFlagsValid1
  csr.io.fpFlags.bits  :=
    Mux(fpFlagsValid0, headEntry.fflags, 0.U(5.W)) |
      Mux(fpFlagsValid1, eHead1.fflags, 0.U(5.W))

  // --- dispatch combinational logic ---
  val f0 = fetchUnit.io.out(0).bits
  val f1 = fetchUnit.io.out(1).bits
  decoder0.io.inst := f0.inst
  decoder1.io.inst := f1.inst
  val di0 = decoder0.io.info
  val di1 = decoder1.io.info

  regFile.io.readAddr(0) := di0.rs1
  regFile.io.readAddr(1) := di0.rs2
  regFile.io.readAddr(2) := di1.rs1
  regFile.io.readAddr(3) := di1.rs2

  fpRegFile.io.readAddr(0) := di0.rs1
  fpRegFile.io.readAddr(1) := di0.rs2
  fpRegFile.io.readAddr(2) := di0.rs3
  fpRegFile.io.readAddr(3) := di1.rs1
  fpRegFile.io.readAddr(4) := di1.rs2
  fpRegFile.io.readAddr(5) := di1.rs3

  def resolveSource(use: Bool, addr: UInt, regData: UInt): SourceInfo = {
    val src = Wire(new SourceInfo)
    src.ready := true.B
    src.value := regData
    src.tag   := 0.U
    when(use) {
      val map = rat(addr)
      src.tag := map.id
      when(map.valid) {
        src.ready := false.B
        src.value := 0.U
        when(rob(map.id).done) {
          src.ready := true.B
          src.value := rob(map.id).result
        }.elsewhen(comp(0).valid && !comp(0).exc && comp(0).idx === map.id) {
          src.ready := true.B
          src.value := comp(0).result
        }.elsewhen(comp(1).valid && !comp(1).exc && comp(1).idx === map.id) {
          src.ready := true.B
          src.value := comp(1).result
        }.elsewhen(comp(2).valid && !comp(2).exc && comp(2).idx === map.id) {
          src.ready := true.B
          src.value := comp(2).result
        }
      }
    }
    src
  }

  def resolveFpSource(use: Bool, addr: UInt, regData: UInt): SourceInfo = {
    val src = Wire(new SourceInfo)
    src.ready := true.B
    src.value := regData
    src.tag   := 0.U
    when(use) {
      val map = frat(addr)
      src.tag := map.id
      when(map.valid) {
        src.ready := false.B
        src.value := 0.U
        when(rob(map.id).done) {
          src.ready := true.B
          src.value := rob(map.id).result
        }.elsewhen(comp(0).valid && !comp(0).exc && comp(0).idx === map.id) {
          src.ready := true.B
          src.value := comp(0).result
        }.elsewhen(comp(1).valid && !comp(1).exc && comp(1).idx === map.id) {
          src.ready := true.B
          src.value := comp(1).result
        }.elsewhen(comp(2).valid && !comp(2).exc && comp(2).idx === map.id) {
          src.ready := true.B
          src.value := comp(2).result
        }
      }
    }
    src
  }

  val src1_0 = resolveSource(di0.useRs1, di0.rs1, regFile.io.readData(0))
  val src2_0 = resolveSource(di0.useRs2, di0.rs2, regFile.io.readData(1))
  val src1_1 = resolveSource(di1.useRs1, di1.rs1, regFile.io.readData(2))
  val src2_1 = resolveSource(di1.useRs2, di1.rs2, regFile.io.readData(3))

  val fpSrc1_0 =
    resolveFpSource(di0.useFpRs1, di0.rs1, fpRegFile.io.readData(0))
  val fpSrc2_0 =
    resolveFpSource(di0.useFpRs2, di0.rs2, fpRegFile.io.readData(1))
  val fpSrc3_0 =
    resolveFpSource(di0.useFpRs3, di0.rs3, fpRegFile.io.readData(2))
  val fpSrc1_1 =
    resolveFpSource(di1.useFpRs1, di1.rs1, fpRegFile.io.readData(3))
  val fpSrc2_1 =
    resolveFpSource(di1.useFpRs2, di1.rs2, fpRegFile.io.readData(4))
  val fpSrc3_1 =
    resolveFpSource(di1.useFpRs3, di1.rs3, fpRegFile.io.readData(5))

  val out0Valid = fetchUnit.io.out(0).valid
  val out1Valid = fetchUnit.io.out(1).valid
  val fpEnabled = p.ExtF.B && csr.io.state.mstatus(14, 13) =/= 0.U
  def fpDecodeLegal(info: DecodeInfo): Bool = {
    val rmOk = !info.rmUsed ||
      Mux(info.rm === 7.U, csr.io.frm <= 4.U, info.rm <= 4.U)
    !usesFpState(info) || (fpEnabled && rmOk)
  }
  val fpLegal0      = fpDecodeLegal(di0)
  val fpLegal1      = fpDecodeLegal(di1)
  val firstFetchExc = f0.fault || !f0.legal || !di0.legal || !fpLegal0
  val firstSysTrap  = di0.opClass === OpClass.system &&
    (di0.systemOp === SystemOp.ecall || di0.systemOp === SystemOp.ebreak)
  val firstExc    = out0Valid && (firstFetchExc || firstSysTrap)
  val firstSerial = firstExc || di0.opClass === OpClass.csr ||
    di0.opClass === OpClass.system
  val secondOk = out1Valid && !f1.fault && f1.legal && di1.legal &&
    fpLegal1 && di1.opClass =/= OpClass.csr && di1.opClass =/= OpClass.system
  val raw01 =
    (di0.writeRd && di0.rd =/= 0.U &&
      ((di1.useRs1 && di1.rs1 === di0.rd) || (di1.useRs2 && di1.rs2 === di0.rd))) ||
      (di0.writeFpRd &&
        ((di1.useFpRs1 && di1.rs1 === di0.rd) ||
          (di1.useFpRs2 && di1.rs2 === di0.rd) ||
          (di1.useFpRs3 && di1.rs3 === di0.rd)))
  val secondEligible = secondOk && !raw01

  val robSpace     = robDepth.U - count
  val dispatchBase =
    out0Valid && !serializeActive && !trapValid && !branchFlush &&
      !csr.io.irq.valid && memState === memIdle && mduState === mduIdle
  val disp1      = dispatchBase && robSpace >= 1.U
  val disp2      = disp1 && !firstSerial && secondEligible && robSpace >= 2.U
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  fetchUnit.io.out(0).ready := disp1
  fetchUnit.io.out(1).ready := disp2
  fetchUnit.io.redirect.valid := trapValid || branchFlush || mretExec || fenceiExec
  fetchUnit.io.redirect.bits.pc := Mux(
    trapValid,
    csr.io.trapPc,
    Mux(
      branchFlush,
      branchFlushTarget,
      Mux(fenceiExec, headEntry.pc + headEntry.len, csr.io.mretPc),
    ),
  )

  val entry0 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry0.valid        := true.B
  entry0.done         := false.B
  entry0.pc           := f0.pc
  entry0.inst         := f0.inst
  entry0.raw          := f0.raw
  entry0.len          := f0.len
  entry0.info         := di0
  entry0.src1Ready    := src1_0.ready
  entry0.src2Ready    := src2_0.ready
  entry0.src1Val      := src1_0.value
  entry0.src2Val      := src2_0.value
  entry0.src1Tag      := src1_0.tag
  entry0.src2Tag      := src2_0.tag
  entry0.fpSrc1Ready  := fpSrc1_0.ready
  entry0.fpSrc2Ready  := fpSrc2_0.ready
  entry0.fpSrc3Ready  := fpSrc3_0.ready
  entry0.fpSrc1Val    := fpSrc1_0.value
  entry0.fpSrc2Val    := fpSrc2_0.value
  entry0.fpSrc3Val    := fpSrc3_0.value
  entry0.fpSrc1Tag    := fpSrc1_0.tag
  entry0.fpSrc2Tag    := fpSrc2_0.tag
  entry0.fpSrc3Tag    := fpSrc3_0.tag
  entry0.nextPc       := f0.pc + f0.len
  entry0.predTaken    := f0.predTaken
  entry0.predTarget   := f0.predTarget
  entry0.predBhtIndex := f0.predBhtIndex
  entry0.exc          := firstExc
  entry0.cause        := Mux(
    f0.fault,
    f0.faultCause,
    Mux(
      firstSysTrap,
      Mux(
        di0.systemOp === SystemOp.ecall,
        TrapCause.EcallFromM.U,
        TrapCause.Breakpoint.U,
      ),
      TrapCause.IllegalInstruction.U,
    ),
  )
  entry0.tval := Mux(
    f0.fault,
    f0.faultTval,
    Mux(
      firstSysTrap,
      Mux(di0.systemOp === SystemOp.ebreak, f0.pc, 0.U),
      f0.raw,
    ),
  )

  val entry1 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry1.valid        := true.B
  entry1.pc           := f1.pc
  entry1.inst         := f1.inst
  entry1.raw          := f1.raw
  entry1.len          := f1.len
  entry1.info         := di1
  entry1.src1Ready    := src1_1.ready
  entry1.src2Ready    := src2_1.ready
  entry1.src1Val      := src1_1.value
  entry1.src2Val      := src2_1.value
  entry1.src1Tag      := src1_1.tag
  entry1.src2Tag      := src2_1.tag
  entry1.fpSrc1Ready  := fpSrc1_1.ready
  entry1.fpSrc2Ready  := fpSrc2_1.ready
  entry1.fpSrc3Ready  := fpSrc3_1.ready
  entry1.fpSrc1Val    := fpSrc1_1.value
  entry1.fpSrc2Val    := fpSrc2_1.value
  entry1.fpSrc3Val    := fpSrc3_1.value
  entry1.fpSrc1Tag    := fpSrc1_1.tag
  entry1.fpSrc2Tag    := fpSrc2_1.tag
  entry1.fpSrc3Tag    := fpSrc3_1.tag
  entry1.nextPc       := f1.pc + f1.len
  entry1.predTaken    := f1.predTaken
  entry1.predTarget   := f1.predTarget
  entry1.predBhtIndex := f1.predBhtIndex

  regFile.io.write(
    0,
  ).valid := canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U
  regFile.io.write(0).bits.addr := headEntry.info.rd
  regFile.io.write(0).bits.data := headEntry.result
  regFile.io.write(
    1,
  ).valid := canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U
  regFile.io.write(1).bits.addr := eHead1.info.rd
  regFile.io.write(1).bits.data := eHead1.result

  fpRegFile.io.write(0).valid     := canCommit0 && headEntry.info.writeFpRd
  fpRegFile.io.write(0).bits.addr := headEntry.info.rd
  fpRegFile.io.write(0).bits.data := headEntry.result
  fpRegFile.io.write(1).valid     := canCommit1 && eHead1.info.writeFpRd
  fpRegFile.io.write(1).bits.addr := eHead1.info.rd
  fpRegFile.io.write(1).bits.data := eHead1.result

  // Sim trace output.
  val trace = WireDefault(0.U.asTypeOf(new CommitTrace))
  when(trapValid) {
    trace.valid     := true.B
    trace.pc        := trapEpc
    trace.inst      := trapInst
    trace.trap      := true.B
    trace.interrupt := trapInterrupt
  }.elsewhen(storeRetire) {
    val st = rob(memIdx)
    trace.valid     := true.B
    trace.pc        := st.pc
    trace.inst      := st.inst
    trace.store     := true.B
    trace.storeAddr := st.stAddr
    trace.storeData := st.stData
    trace.storeStrb := st.stStrb
  }.otherwise {
    when(canCommit0) {
      trace.valid    := true.B
      trace.pc       := headEntry.pc
      trace.inst     := headEntry.inst
      trace.regWrite := headEntry.info.writeRd && headEntry.info.rd =/= 0.U
      trace.rd       := headEntry.info.rd
      trace.wdata    := headEntry.result
    }
    when(canCommit1) {
      trace.valid1    := true.B
      trace.pc1       := eHead1.pc
      trace.inst1     := eHead1.inst
      trace.regWrite1 := eHead1.info.writeRd && eHead1.info.rd =/= 0.U
      trace.rd1       := eHead1.info.rd
      trace.wdata1    := eHead1.result
    }
  }

  val branchResolved = (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  val issueCount =
    Cat(0.U(1.W), sel0Valid.asUInt) + Cat(0.U(1.W), sel1Valid.asUInt)
  val stallFetchEmpty = !out0Valid && !trapValid && !branchFlush
  val stallRobFull    =
    out0Valid && robSpace === 0.U && !trapValid && !branchFlush
  val stallDependency = issueEnable && !sel0Valid && !serialAtHead &&
    pendingPrefix(robDepth) && memState === memIdle && mduState === mduIdle
  val stallSerial = serializeActive || serialAtHead
  val stallMem    = memState =/= memIdle
  val stallMdu    = mduState =/= mduIdle
  if (p.Sim) {
    io.sim.get.trace                 := trace
    io.sim.get.state.pc              := archPc
    io.sim.get.state.regs            := regFile.io.regs
    io.sim.get.state.fregs           := fpRegFile.io.regs
    io.sim.get.state.csrs            := csr.io.state
    io.sim.get.stats.branch          := branchResolved
    io.sim.get.stats.branchMiss      := branchFlush
    io.sim.get.stats.redirect        := branchFlush
    io.sim.get.stats.issue           := issueCount
    io.sim.get.stats.dispatch        := allocCount
    io.sim.get.stats.stallFetchEmpty := stallFetchEmpty
    io.sim.get.stats.stallRobFull    := stallRobFull
    io.sim.get.stats.stallDependency := stallDependency
    io.sim.get.stats.stallSerial     := stallSerial
    io.sim.get.stats.stallMem        := stallMem
    io.sim.get.stats.stallMdu        := stallMdu
  }
  io.imem <> fetchUnit.io.imem

  // --- ROB RAT rebuild for branch flush ---
  val branchDist = (branchFlushIdx - head)(3, 0)
  val survivors  = Cat(0.U(1.W), branchDist) + 1.U

  val ratFlushed =
    WireDefault(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  val fratFlushed =
    WireDefault(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  for (r <- 0 until 32) {
    ratFlushed(r).valid  := false.B
    ratFlushed(r).id     := 0.U
    fratFlushed(r).valid := false.B
    fratFlushed(r).id    := 0.U
  }
  for (i <- 0 until robDepth) {
    val idx  = (head + i.U)(3, 0)
    val dist = (idx - head)(3, 0)
    when(i.U < survivors && rob(idx).valid && rob(idx).info.writeRd &&
      rob(idx).info.rd =/= 0.U) {
      ratFlushed(rob(idx).info.rd).valid := true.B
      ratFlushed(rob(idx).info.rd).id    := idx
    }
    when(i.U < survivors && rob(idx).valid && rob(idx).info.writeFpRd) {
      fratFlushed(rob(idx).info.rd).valid := true.B
      fratFlushed(rob(idx).info.rd).id    := idx
    }
  }

  // --- ROB entry updates ---
  when(!trapValid) {
    for (k <- 0 until 3) {
      when(comp(k).valid) {
        rob(comp(k).idx).done   := true.B
        rob(comp(k).idx).issued := true.B
        rob(comp(k).idx).result := comp(k).result
        rob(comp(k).idx).fflags := comp(k).fflags
        rob(comp(k).idx).nextPc := comp(k).nextPc
        when(comp(k).exc) {
          rob(comp(k).idx).exc   := true.B
          rob(comp(k).idx).cause := comp(k).cause
          rob(comp(k).idx).tval  := comp(k).tval
        }
        when(comp(k).store) {
          rob(comp(k).idx).store     := true.B
          rob(comp(k).idx).stAddr    := comp(k).stAddr
          rob(comp(k).idx).stData    := comp(k).stData
          rob(comp(k).idx).stStrb    := comp(k).stStrb
          rob(comp(k).idx).stEffAddr := comp(k).stEff
        }
      }
    }

    for (i <- 0 until robDepth) {
      for (k <- 0 until 3) {
        when(comp(k).valid && !comp(k).exc) {
          when(!rob(i).src1Ready && rob(i).src1Tag === comp(k).idx) {
            rob(i).src1Ready := true.B
            rob(i).src1Val   := comp(k).result
          }
          when(!rob(i).src2Ready && rob(i).src2Tag === comp(k).idx) {
            rob(i).src2Ready := true.B
            rob(i).src2Val   := comp(k).result
          }
          when(!rob(i).fpSrc1Ready && rob(i).fpSrc1Tag === comp(k).idx) {
            rob(i).fpSrc1Ready := true.B
            rob(i).fpSrc1Val   := comp(k).result
          }
          when(!rob(i).fpSrc2Ready && rob(i).fpSrc2Tag === comp(k).idx) {
            rob(i).fpSrc2Ready := true.B
            rob(i).fpSrc2Val   := comp(k).result
          }
          when(!rob(i).fpSrc3Ready && rob(i).fpSrc3Tag === comp(k).idx) {
            rob(i).fpSrc3Ready := true.B
            rob(i).fpSrc3Val   := comp(k).result
          }
        }
      }
    }

    when(disp1) {
      rob(tail) := entry0
    }
    when(disp2) {
      rob(tailNext) := entry1
    }
    when(loadStart) {
      rob(sel0Idx).issued  := true.B
      rob(sel0Idx).fwdData := fwdData
      rob(sel0Idx).fwdMask := fwdMask
    }
    when(mduStart) {
      rob(sel0Idx).issued := true.B
    }
    when(fpuReqFire) {
      rob(sel0Idx).issued := true.B
    }

    when(branchFlush) {
      for (i <- 0 until robDepth) {
        val dist = (i.U(4.W) - head)(3, 0)
        when(rob(i).valid && dist > branchDist) {
          rob(i).valid := false.B
        }
      }
    }.otherwise {
      when(canCommit0) {
        rob(head).valid := false.B
      }
      when(canCommit1) {
        rob(headNext).valid := false.B
      }
      when(storeRetire) {
        rob(memIdx).valid := false.B
      }
    }
  }

  // --- RAT updates ---
  when(trapValid) {
    for (r <- 0 until 32) {
      rat(r).valid  := false.B
      frat(r).valid := false.B
    }
  }.elsewhen(branchFlush) {
    rat  := ratFlushed
    frat := fratFlushed
  }.otherwise {
    when(canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U &&
      rat(headEntry.info.rd).valid && rat(headEntry.info.rd).id === head) {
      rat(headEntry.info.rd).valid := false.B
    }
    when(canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U &&
      rat(eHead1.info.rd).valid && rat(eHead1.info.rd).id === headNext) {
      rat(eHead1.info.rd).valid := false.B
    }
    when(disp1 && di0.writeRd && di0.rd =/= 0.U) {
      rat(di0.rd).valid := true.B
      rat(di0.rd).id    := tail
    }
    when(disp2 && di1.writeRd && di1.rd =/= 0.U) {
      rat(di1.rd).valid := true.B
      rat(di1.rd).id    := tailNext
    }
    when(canCommit0 && headEntry.info.writeFpRd &&
      frat(headEntry.info.rd).valid && frat(headEntry.info.rd).id === head) {
      frat(headEntry.info.rd).valid := false.B
    }
    when(canCommit1 && eHead1.info.writeFpRd &&
      frat(eHead1.info.rd).valid && frat(eHead1.info.rd).id === headNext) {
      frat(eHead1.info.rd).valid := false.B
    }
    when(disp1 && di0.writeFpRd) {
      frat(di0.rd).valid := true.B
      frat(di0.rd).id    := tail
    }
    when(disp2 && di1.writeFpRd) {
      frat(di1.rd).valid := true.B
      frat(di1.rd).id    := tailNext
    }
  }

  // --- pointers, state, and memories ---
  when(trapValid) {
    head            := 0.U
    tail            := 0.U
    count           := 0.U
    archPc          := csr.io.trapPc
    serializeActive := false.B
    memState        := memIdle
    mduState        := mduIdle
    fpuState        := fpuIdle
    for (i <- 0 until robDepth) {
      rob(i).valid := false.B
    }
  }.elsewhen(branchFlush) {
    val newTail = (branchFlushIdx + 1.U)(3, 0)
    tail            := newTail
    count           := survivors
    serializeActive := false.B
  }.otherwise {
    head  := (head + commitCount)(3, 0)
    tail  := (tail + allocCount)(3, 0)
    count := (count - commitCount + allocCount)(4, 0)

    when(disp1 && firstSerial) {
      serializeActive := true.B
      serializeId     := tail
    }
    when((canCommit0 && head === serializeId) ||
      (canCommit1 && headNext === serializeId)) {
      serializeActive := false.B
    }

    when(storeRetire) {
      archPc := rob(memIdx).nextPc
    }.elsewhen(canCommit1) {
      archPc := eHead1.nextPc
    }.elsewhen(canCommit0) {
      archPc := headEntry.nextPc
    }

  }

  when(!trapValid) {
    // Memory bus state machine.
    when(memState === memIdle) {
      when(storeCommitStart) {
        memState := memStoReq
        memIdx   := head
      }.elsewhen(loadStart) {
        memState   := memLoadReq
        memIdx     := sel0Idx
        memEffAddr := loadAddr
      }
    }.elsewhen(memState === memLoadReq) {
      when(io.dmem.req.ready) {
        memState := memLoadRsp
      }
    }.elsewhen(memState === memLoadRsp) {
      when(io.dmem.resp.valid) {
        memState := memIdle
      }
    }.elsewhen(memState === memStoReq) {
      when(io.dmem.req.ready) {
        memState := memStoRsp
      }
    }.elsewhen(memState === memStoRsp) {
      when(io.dmem.resp.valid) {
        memState := memIdle
      }
    }

    // MDU state machine.
    when(mduState === mduIdle) {
      when(mduStart) {
        mduState := mduReq
        mduIdx   := sel0Idx
      }
    }.elsewhen(mduState === mduReq) {
      when(mdu.io.req.ready) {
        mduState := mduRsp
      }
    }.elsewhen(mduState === mduRsp) {
      when(mdu.io.resp.valid) {
        mduState := mduIdle
      }
    }

    // FPU state machine.
    when(fpuState === fpuIdle) {
      when(fpuReqFire) {
        fpuState := fpuBusy
        fpuIdx   := sel0Idx
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake) {
        fpuState := fpuIdle
      }
    }
  }

}
