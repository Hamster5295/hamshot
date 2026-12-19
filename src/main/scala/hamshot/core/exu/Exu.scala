package hamshot.core.exu

import chisel3._
import chisel3.dontTouch
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuUpdate
import hamshot.core.lsu.LsuReq
import hamshot.core.lsu.LsuSync
import hamshot.core.rob.Completion
import hamshot.core.rob.ExecuteEntry
import hamshot.core.rob.IssueToken
import hamshot.core.rob.RegWrite
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass
import hamshot.utils.CoreUtils.branchTaken

class ExuIO(implicit p: HamshotParameter) extends Bundle {
  val issue     = Input(Vec(2, Valid(new IssueToken)))
  val executing = Output(Vec(2, new IssueToken))
  val active    = Output(Vec(2, Bool()))
  val operands  = Input(Vec(2, new ExecuteEntry))
  val hold      = Output(Bool())
  val stallMdu  = Output(Bool())
  val draining  = Input(Bool())

  val csrFrm      = Input(UInt(3.W))
  val trapValid   = Input(Bool())
  val robHead     = Input(UInt(RobConfig.IdxWidth.W))
  val lsuCompBusy = Input(Bool())

  val lsuLateValid          = Input(Bool())
  val lsuStoreRespHandshake = Input(Bool())
  val lsuLoadFull           = Input(Bool())
  val lsuSync               = Input(new LsuSync)
  val lsuBypassHit          = Input(Bool())
  val lsuBypassData         = Input(UInt(32.W))
  val lsuBypassEff          = Input(UInt(32.W))
  val lsuBypassFunc         = Input(UInt(3.W))

  val comp       = Output(Vec(2, new Completion))
  val mulComp    = Output(Valid(new Completion))
  val bypassComp = Output(new Completion)
  val mulWake    = Output(Valid(UInt(p.PhysWidth.W)))
  val mulBypass  = Output(Vec(2, Valid(new RegWrite)))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val branchFlushTarget = Output(UInt(32.W))
  val bpuUpdate         = Output(Valid(new BpuUpdate))

  val lsuReqValid  = Output(Bool())
  val lsuReqIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val lsuReqEntry  = Output(new LsuReq)
  val fastReqValid = Output(Bool())
  val fastReqIdx   = Output(UInt(RobConfig.IdxWidth.W))
  val fastReqEntry = Output(new LsuReq)

  val asyncResp           = Output(Bool())
  val asyncPd             = Output(UInt(p.PhysWidth.W))
  val issueCount          = Output(UInt(2.W))
  val branchResolved      = Output(Bool())
  val issue0              = Output(Bool())
  val issue1              = Output(Bool())
  val stallStageLoad      = Output(Bool())
  val stallStageAsync     = Output(Bool())
  val stallStageStore     = Output(Bool())
  val branchFlushKind     = Output(UInt(2.W))
  val branchFlushPc       = Output(UInt(32.W))
  val branchFlushTaken    = Output(Bool())
  val branchFlushBhtIndex = Output(UInt(p.Branch.Gshare.GhrWidth.W))
  val branchFlushRasPtr   = Output(UInt(p.Branch.RetAddrStack.PtrWidth.W))
}

/**
  * Registered issue tokens address the PRF and payload in parallel. Execute
  * holds the pair atomically under load backpressure and while a long-latency
  * result borrows port zero. A redirect cancels the next pair, not the
  * current pair: a younger same-pair operation can only be a speculative ALU.
  */
class MulResult(implicit p: HamshotParameter) extends Bundle {
  val idx    = UInt(RobConfig.IdxWidth.W)
  val pd     = UInt(p.PhysWidth.W)
  val result = UInt(32.W)
}

class Exu(implicit p: HamshotParameter) extends Module {
  val io = IO(new ExuIO)

  val alu0          = Module(new Alu)
  val alu1          = Module(new Alu)
  val mdu           = Module(new Mdu)
  val fpu           = if (p.ExtF) Some(Module(new Fpu)) else None
  val fpuRespValid  = WireDefault(false.B)
  val fpuRespResult = WireDefault(0.U(32.W))
  val fpuRespFflags = WireDefault(0.U(5.W))
  val fpuReqReady   = WireDefault(false.B)

  val mduIdle  = 0.U(1.W)
  val mduRsp   = 1.U(1.W)
  val mduState = RegInit(mduIdle)
  val mduIdx   = RegInit(0.U(RobConfig.IdxWidth.W))
  val mduPd    = RegInit(0.U(p.PhysWidth.W))

  val fpuIdle  = 0.U(1.W)
  val fpuBusy  = 1.U(1.W)
  val fpuState = RegInit(fpuIdle)
  val fpuIdx   = RegInit(0.U(RobConfig.IdxWidth.W))
  val fpuPd    = RegInit(0.U(p.PhysWidth.W))

  val killActive = RegInit(false.B)
  val killHead   = RegInit(0.U(RobConfig.IdxWidth.W))
  val killAge    = RegInit(0.U(RobConfig.IdxWidth.W))
  // Slow in-flight operations cannot survive a redirect that targets an older
  // control instruction; their completion would otherwise escape the flush.
  val mduKilled = mduState =/= mduIdle && killActive &&
    ((mduIdx - killHead) > killAge)
  val fpuKilled = fpuState =/= fpuIdle && killActive &&
    ((fpuIdx - killHead) > killAge)

  val mulPending = RegInit(
    VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new MulResult)))),
  )
  val mulS1V      = RegInit(false.B)
  val mulS1Idx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val mulS1Pd     = RegInit(0.U(p.PhysWidth.W))
  val mulS1A      = RegInit(0.U(32.W))
  val mulS1B      = RegInit(0.U(32.W))
  val mulS1Op     = RegInit(0.U(3.W))
  val mulHead     = mulPending(0)
  val mulComplete = mulHead.valid && !io.lsuCompBusy
  // Reserve space using only the registered queue occupancy. Letting the
  // current LSU completion combinationally free a slot would feed the L1D
  // response state into execute-stage hold and the next memory request.
  val mulSpace    = !(mulPending(0).valid && mulPending(1).valid)
  val bypassV     = RegInit(false.B)
  val bypassIdx   = RegInit(0.U(RobConfig.IdxWidth.W))
  val bypassPd    = RegInit(0.U(p.PhysWidth.W))
  val bypassRaw   = RegInit(0.U(32.W))
  val bypassEff   = RegInit(0.U(32.W))
  val bypassFunc  = RegInit(0.U(3.W))
  val bypassSync  = RegInit(false.B)
  val bypassExc   = RegInit(false.B)
  val bypassCause = RegInit(0.U(6.W))

  val activeTok   = Reg(Vec(2, new IssueToken))
  val activeValid = RegInit(VecInit(Seq.fill(2)(false.B)))
  // Compare captured tokens against the registered flush reference instead of
  // feeding issue selection through the kill decision in one cycle.
  val activeKilled = VecInit((0 until 2).map { k =>
    killActive &&
    ((activeTok(k).idx - killHead) > killAge)
  })
  // EX/MEM register for load/store requests: EX computes the effective
  // address, and the LSU performs forwarding/queueing from this register.
  val aguValid  = RegInit(false.B)
  val aguIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val aguReq    = RegInit(0.U.asTypeOf(new LsuReq))
  val issIdx0   = activeTok(0).idx
  val issIdx1   = activeTok(1).idx
  val issValid0 = activeValid(0) && !activeKilled(0)
  val issValid1 = activeValid(1) && !activeKilled(1)
  val tok0      = activeTok(0)
  val tok1      = activeTok(1)
  val issPd0    = tok0.pd
  val issPd1    = tok1.pd
  for (i <- 0 until 2) io.executing(i) := activeTok(i)
  io.active                            := VecInit(issValid0, issValid1)
  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))

  val comp = WireDefault(0.U.asTypeOf(Vec(2, new Completion)))

  def isFast(op: OpClass.Type): Bool =
    op === OpClass.alu || op === OpClass.lui || op === OpClass.auipc ||
      op === OpClass.jal || op === OpClass.jalr || op === OpClass.branch

  def isCtrlClass(op: OpClass.Type): Bool =
    op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr

  // Multiply results and branches occupy distinct ROB entries, so equality
  // does not need to be excluded here.
  def youngerThan(idx: UInt, ref: UInt): Bool =
    (idx - io.robHead) > (ref - io.robHead)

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

  def controlTarget(e: ExecuteEntry): UInt = {
    val pcImm      = e.pc + e.info.imm
    val jalrTarget = (e.src1Val + e.info.imm) & "hfffffffe".U
    Mux(e.info.opClass === OpClass.jalr, jalrTarget, pcImm)
  }

  def executeSlot(
      e:          ExecuteEntry,
      aluRes:     UInt,
      taken:      Bool,
      ctrlTarget: UInt,
  ): (UInt, UInt, Bool) = {
    val nextPc = WireDefault(e.pc + e.len)
    val ctrl   = WireDefault(false.B)
    val nonAlu = WireDefault(e.info.imm)
    switch(e.info.opClass) {
      is(OpClass.lui)(nonAlu   := e.info.imm)
      is(OpClass.auipc)(nonAlu := e.pc + e.info.imm)
      is(OpClass.jal) {
        nonAlu := e.pc + e.len
        nextPc := ctrlTarget
        ctrl   := true.B
      }
      is(OpClass.jalr) {
        nonAlu := e.pc + e.len
        nextPc := ctrlTarget
        ctrl   := true.B
      }
      is(OpClass.branch) {
        nextPc := Mux(taken, ctrlTarget, e.pc + e.len)
        ctrl   := taken
      }
    }
    (nonAlu, nextPc, ctrl)
  }

  def updatePredictor(e: ExecuteEntry, taken: Bool, target: UInt): Unit =
    when(isCtrlClass(e.info.opClass)) {
      bpuUpdate.valid         := true.B
      bpuUpdate.bits.pc       := e.pc
      bpuUpdate.bits.target   := target
      bpuUpdate.bits.taken    := taken
      bpuUpdate.bits.isBranch := e.info.opClass === OpClass.branch
      bpuUpdate.bits.bhtIndex := e.predBhtIndex
      bpuUpdate.bits.isCall   :=
        (e.info.opClass === OpClass.jal || e.info.opClass === OpClass.jalr) &&
          e.info.rd === 1.U
      bpuUpdate.bits.isReturn := e.info.opClass === OpClass.jalr &&
        (e.info.rs1 === 1.U || e.info.rs1 === 5.U)
      bpuUpdate.bits.isIndirect := e.info.opClass === OpClass.jalr
      bpuUpdate.bits.retAddr    := e.pc + e.len
    }

  val e0          = io.operands(0)
  val e1          = io.operands(1)
  val drain       = io.draining
  val mduRespTake =
    mduState === mduRsp && mdu.io.resp.valid && !drain && !mduKilled
  val fpuRespTake =
    fpuState === fpuBusy && fpuRespValid && !drain && !fpuKilled
  val asyncResp = mduRespTake || fpuRespTake
  // Keep kill decisions off the stage-hold path; a killed load/mul can only
  // cause an unnecessary conservative stall when its resource is full.
  val stage0IsLoad     = activeValid(0) && tok0.load
  val stage1IsLoad     = activeValid(1) && tok1.load
  val stageLoadBlocked = (stage0IsLoad || stage1IsLoad) && io.lsuLoadFull
  val aguBlocked       = aguValid && aguReq.load && io.lsuLoadFull
  val mulStall         = activeValid(0) && tok0.mul && !mulSpace
  val slowBlocked      = activeValid(0) && (tok0.div || tok0.fp) &&
    (mduState =/= mduIdle || fpuState =/= fpuIdle)
  val stageHold =
    stageLoadBlocked || aguBlocked || asyncResp || drain || mulStall ||
      slowBlocked
  val execEnable  = !stageHold
  val stageValid0 = issValid0 && execEnable
  val stageValid1 = issValid1 && execEnable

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

  val ctrlTarget0               = controlTarget(e0)
  val ctrlTarget1               = controlTarget(e1)
  val (nonAlu0, nextPc0, ctrl0) =
    executeSlot(e0, alu0.io.result, branchTaken0, ctrlTarget0)
  val (nonAlu1, nextPc1, ctrl1) =
    executeSlot(e1, alu1.io.result, branchTaken1, ctrlTarget1)
  dontTouch(nonAlu0)
  dontTouch(nonAlu1)
  val result0 = Mux(e0.info.opClass === OpClass.alu, alu0.io.result, nonAlu0)
  val result1 = Mux(e1.info.opClass === OpClass.alu, alu1.io.result, nonAlu1)

  val fast0 = !tok0.load && !tok0.store && !tok0.mul && !tok0.div && !tok0.fp
  val fast1 = !tok1.load && !tok1.store && !tok1.mul && !tok1.div && !tok1.fp
  val fast0Valid = stageValid0 && fast0
  val fast1Valid = stageValid1 && fast1
  val s0Load     = stageValid0 && tok0.load
  val s0Store    = stageValid0 && tok0.store
  val s0MduFast  = stageValid0 && tok0.mul
  val s0MduSlow  = stageValid0 && tok0.div
  val s0Fp       = stageValid0 && tok0.fp
  val s1Load     = stageValid1 && tok1.load
  val s1Store    = stageValid1 && tok1.store
  // The operand/address mux only depends on the registered active tokens;
  // kill comparison is kept on the valid path so it cannot feed the AGU/MMU.
  val slot0Mem   = activeValid(0) && (tok0.load || tok0.store)
  val slot1Mem   = activeValid(1) && (tok1.load || tok1.store)
  val lsuOnSlot1 = !slot0Mem && slot1Mem

  def mispredict(e: ExecuteEntry, taken: Bool): Bool = {
    val isBr          = e.info.opClass === OpClass.branch
    val isJal         = e.info.opClass === OpClass.jal
    val isJalr        = e.info.opClass === OpClass.jalr
    val target        = e.pc + e.info.imm
    val brTargetMatch = target === e.targetAddr
    // (src1 + imm) & ~1 == target  <=>  src1 == target - imm or target + 1 - imm.
    val jalrBase  = e.targetAddr - e.info.imm
    val jalrMatch = !e.targetAddr(0) &&
      (e.src1Val === jalrBase || e.src1Val === (jalrBase + 1.U))
    val misBr = Mux(
      taken,
      !e.predTaken || !brTargetMatch,
      e.predTaken,
    )
    val misNonBr = (isJal && (!e.predTaken || !brTargetMatch)) ||
      (isJalr && (!e.predTaken || !jalrMatch))
    Mux(isBr, misBr, misNonBr)
  }
  val mispredict0 =
    fast0Valid && !io.trapValid && mispredict(e0, branchTaken0)
  val mispredict1 =
    fast1Valid && !io.trapValid && mispredict(e1, branchTaken1)

  val mduReqFire = s0MduSlow && mduState === mduIdle && mdu.io.req.ready

  val fpRmResolved = Mux(e0.info.rm === 7.U, io.csrFrm, e0.info.rm)
  val fpStart      =
    if (p.ExtF) s0Fp && fpuState === fpuIdle else false.B
  if (p.ExtF) {
    val fp = fpu.get
    fp.io.req.valid     := fpStart
    fp.io.req.bits.op   := e0.info.fpOp
    fp.io.req.bits.src1 := e0.src1Val
    fp.io.req.bits.src2 := e0.src2Val
    fp.io.req.bits.src3 := e0.src3Val
    fp.io.req.bits.rm   := fpRmResolved
    fp.io.resp.ready    := fpuState === fpuBusy && !drain && !fpuKilled
    fp.io.flush         := io.trapValid || fpuKilled
    fpuReqReady         := fp.io.req.ready
    fpuRespValid        := fp.io.resp.valid
    fpuRespResult       := fp.io.resp.bits.result
    fpuRespFflags       := fp.io.resp.bits.fflags
  }
  val fpuReqFire = fpStart && fpuReqReady

  val activeMem    = s0Load || s0Store || s1Load || s1Store
  val activeMemIdx = Mux(lsuOnSlot1, issIdx1, issIdx0)
  val activeMemPd  = Mux(lsuOnSlot1, issPd1, issPd0)
  val memSrc1Val   = Mux(lsuOnSlot1, e1.src1Val, e0.src1Val)
  val memSrc2Val   = Mux(lsuOnSlot1, e1.src2Val, e0.src2Val)
  val memImm       = Mux(lsuOnSlot1, e1.info.imm, e0.info.imm)
  val memFunct3    = Mux(lsuOnSlot1, e1.info.funct3, e0.info.funct3)
  val activeLsuReq = WireDefault(0.U.asTypeOf(new LsuReq))
  activeLsuReq.effAddr      := memSrc1Val + memImm
  activeLsuReq.storeDataRaw := memSrc2Val
  activeLsuReq.funct3       := memFunct3
  activeLsuReq.load         := Mux(lsuOnSlot1, tok1.load, tok0.load)
  activeLsuReq.store        := Mux(lsuOnSlot1, tok1.store, tok0.store)
  activeLsuReq.pd           := activeMemPd

  val captureMem = activeMem
  io.lsuReqValid  := aguValid && !aguBlocked
  io.lsuReqIdx    := aguIdx
  io.lsuReqEntry  := aguReq
  io.fastReqValid := activeMem && activeLsuReq.load
  io.fastReqIdx   := activeMemIdx
  io.fastReqEntry := activeLsuReq

  when(fast0Valid) {
    comp(0).valid      := true.B
    comp(0).idx        := issIdx0
    comp(0).pd         := issPd0
    comp(0).result     := result0
    comp(0).nextPc     := e0.targetAddr
    comp(0).taken      := isCtrlClass(e0.info.opClass) && e0.predTaken
    comp(0).predTarget := isCtrlClass(e0.info.opClass)
    updatePredictor(e0, ctrl0, ctrlTarget0)
  }
  when(fast1Valid) {
    comp(1).valid      := true.B
    comp(1).idx        := issIdx1
    comp(1).pd         := issPd1
    comp(1).result     := result1
    comp(1).nextPc     := e1.targetAddr
    comp(1).taken      := isCtrlClass(e1.info.opClass) && e1.predTaken
    comp(1).predTarget := isCtrlClass(e1.info.opClass)
    updatePredictor(e1, ctrl1, ctrlTarget1)
  }

  val asyncPd = Mux(mduRespTake, mduPd, fpuPd)
  when(asyncResp) {
    comp(0).valid  := true.B
    comp(0).idx    := Mux(mduRespTake, mduIdx, fpuIdx)
    comp(0).pd     := asyncPd
    comp(0).fflags := Mux(fpuRespTake, fpuRespFflags, 0.U)
  }
  val asyncResult = Mux(mduRespTake, mdu.io.resp.bits.result, fpuRespResult)
  comp(0).result := Mux(asyncResp, asyncResult, result0)
  comp(1).result := result1

  val loadBypassFire = io.lsuBypassHit && !io.trapValid
  val syncFire       = io.lsuSync.valid && !io.trapValid
  if (p.Sim) assert(!(loadBypassFire && syncFire))
  val bypassIdxNext = aguIdx
  val bypassPdNext  = aguReq.pd
  val bypassResult  = Mux(
    bypassSync,
    bypassRaw,
    extractLoad(bypassRaw, bypassEff, bypassFunc),
  )
  io.bypassComp        := 0.U.asTypeOf(new Completion)
  io.bypassComp.valid  := bypassV
  io.bypassComp.idx    := bypassIdx
  io.bypassComp.pd     := bypassPd
  io.bypassComp.result := bypassResult
  io.bypassComp.exc    := bypassExc
  io.bypassComp.cause  := bypassCause
  io.bypassComp.tval   := Mux(bypassSync, bypassRaw, 0.U)

  // Two-stage fixed-latency multiply: EX captures operands into the S1
  // register; the following cycle forms the product and appends it to the
  // two-entry result queue. S1 records are woken early so consumers execute as
  // soon as the result is present in the queue/bypass.
  val mulCalcFull   = (mulS1A.asSInt * mulS1B.asSInt)(63, 0)
  val mulCalcLo     = mulCalcFull(31, 0).asUInt
  val mulCalcHi     = mulCalcFull(63, 32).asUInt
  val mulCorrA      = Mux(mulS1B(31), mulS1A, 0.U(32.W))
  val mulCorrB      = Mux(mulS1A(31), mulS1B, 0.U(32.W))
  val mulCorrAB     = mulCorrA + mulCorrB
  val mulCorrection = MuxLookup(mulS1Op, 0.U(32.W))(
    Seq(2.U -> mulCorrA, 3.U -> mulCorrAB),
  )
  val mulCalcHiRes = mulCalcHi + mulCorrection
  val mulCalcRes   = Mux(mulS1Op === 0.U, mulCalcLo, mulCalcHiRes)

  val captureMul = s0MduFast && !io.trapValid
  val captured   = Wire(Valid(new MulResult))
  captured.valid       := mulS1V
  captured.bits.idx    := mulS1Idx
  captured.bits.pd     := mulS1Pd
  captured.bits.result := mulCalcRes

  io.mulComp.valid       := mulComplete
  io.mulComp.bits        := 0.U.asTypeOf(new Completion)
  io.mulComp.bits.valid  := mulComplete
  io.mulComp.bits.idx    := mulHead.bits.idx
  io.mulComp.bits.pd     := mulHead.bits.pd
  io.mulComp.bits.result := mulHead.bits.result
  io.mulWake.valid       := mulS1V && mulS1Pd.orR
  io.mulWake.bits        := mulS1Pd

  val oldAfterPop = Wire(Vec(2, Valid(new MulResult)))
  oldAfterPop(0).valid :=
    Mux(mulComplete, mulPending(1).valid, mulPending(0).valid)
  oldAfterPop(0).bits :=
    Mux(mulComplete, mulPending(1).bits, mulPending(0).bits)
  oldAfterPop(1).valid := Mux(mulComplete, false.B, mulPending(1).valid)
  oldAfterPop(1).bits  := mulPending(1).bits
  if (p.Sim) {
    assert(
      PopCount(
        VecInit(oldAfterPop.map(_.valid) :+ captured.valid).asUInt,
      ) <= 2.U,
      "MUL result queue overflow",
    )
  }
  val mulNext = Wire(Vec(2, Valid(new MulResult)))
  mulNext(0).valid := oldAfterPop(0).valid || captured.valid
  mulNext(0).bits  :=
    Mux(oldAfterPop(0).valid, oldAfterPop(0).bits, captured.bits)
  mulNext(1).valid :=
    oldAfterPop(0).valid && (oldAfterPop(1).valid || captured.valid)
  mulNext(1).bits :=
    Mux(oldAfterPop(1).valid, oldAfterPop(1).bits, captured.bits)

  for (i <- 0 until 2) {
    io.mulBypass(i).valid     := mulPending(i).valid
    io.mulBypass(i).bits.addr := mulPending(i).bits.pd
    io.mulBypass(i).bits.data := mulPending(i).bits.result
  }

  mdu.io.req.valid   := s0MduSlow && mduState === mduIdle
  mdu.io.req.bits.op := e0.info.funct3
  mdu.io.req.bits.a  := e0.src1Val
  mdu.io.req.bits.b  := e0.src2Val
  mdu.io.resp.ready  := mduState === mduRsp && !drain && !mduKilled
  mdu.io.flush       := io.trapValid || mduKilled

  io.hold := stageHold
  // Select redirect metadata from the control slot without waiting for the
  // compare/mispredict decision; flushNow only qualifies it at the core top.
  val flushSlot1 = issValid1 && isCtrlClass(e1.info.opClass)
  def ctrlKind(e: ExecuteEntry): UInt =
    Mux(
      e.info.opClass === OpClass.branch,
      0.U(2.W),
      Mux(e.info.opClass === OpClass.jal, 1.U(2.W), 2.U(2.W)),
    )
  val flushIdx    = Mux(flushSlot1, issIdx1, issIdx0)
  val flushTarget = Mux(flushSlot1, nextPc1, nextPc0)
  val flushPc     = Mux(flushSlot1, e1.pc, e0.pc)
  val flushTaken  = Mux(flushSlot1, ctrl1, ctrl0)
  val flushType   = Mux(flushSlot1, ctrlKind(e1), ctrlKind(e0))
  val flushBht    = Mux(flushSlot1, e1.predBhtIndex, e0.predBhtIndex)
  val flushRas    = Mux(flushSlot1, e1.predRasPtr, e0.predRasPtr)
  val branchFlush = mispredict0 || mispredict1

  when(io.trapValid) {
    activeValid := VecInit(false.B, false.B)
  }.otherwise {
    when(!stageHold) {
      activeTok   := VecInit(io.issue.map(_.bits))
      activeValid := VecInit(io.issue.map(_.valid))
      killActive  := branchFlush
      killHead    := io.robHead
      killAge     := flushIdx - io.robHead
    }
  }

  io.comp              := comp
  io.branchFlush       := branchFlush
  io.branchFlushIdx    := flushIdx
  io.branchFlushTarget := flushTarget
  io.bpuUpdate         := bpuUpdate
  io.asyncResp         := asyncResp
  io.asyncPd           := asyncPd
  io.issueCount        := PopCount(io.issue.map(_.valid))
  io.branchResolved    := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  io.stallMdu            := mduState =/= mduIdle
  io.issue0              := io.issue(0).valid
  io.issue1              := io.issue(1).valid
  io.stallStageLoad      := stageLoadBlocked
  io.stallStageAsync     := asyncResp
  io.stallStageStore     := io.lsuStoreRespHandshake
  io.branchFlushKind     := flushType
  io.branchFlushPc       := flushPc
  io.branchFlushTaken    := flushTaken
  io.branchFlushBhtIndex := flushBht
  io.branchFlushRasPtr   := flushRas

  when(io.trapValid) {
    aguValid := false.B
  }.elsewhen(!aguBlocked) {
    aguValid := captureMem
    when(captureMem) {
      aguIdx := activeMemIdx
      aguReq := activeLsuReq
    }
  }

  when(io.trapValid) {
    mduState                      := mduIdle
    fpuState                      := fpuIdle
    bypassV                       := false.B
    mulS1V                        := false.B
    for (q <- mulPending) q.valid := false.B
  }.otherwise {
    bypassV     := loadBypassFire || syncFire
    bypassIdx   := bypassIdxNext
    bypassPd    := Mux(syncFire, 0.U, bypassPdNext)
    bypassRaw   := Mux(loadBypassFire, io.lsuBypassData, io.lsuSync.tval)
    bypassEff   := io.lsuBypassEff
    bypassFunc  := io.lsuBypassFunc
    bypassSync  := syncFire
    bypassExc   := syncFire && io.lsuSync.exc
    bypassCause := io.lsuSync.cause
    mulS1V      := captureMul
    when(captureMul) {
      mulS1Idx := issIdx0
      mulS1Pd  := issPd0
      mulS1A   := e0.src1Val
      mulS1B   := e0.src2Val
      mulS1Op  := e0.info.funct3
    }
    for (r <- 0 until 2) {
      // Compare against both possible branch indices in parallel so the
      // ALU/mispredict result only drives the final combine.
      val idx   = mulNext(r).bits.idx
      val kill0 = mispredict0 && youngerThan(idx, issIdx0)
      val kill1 = mispredict1 && youngerThan(idx, issIdx1)
      mulPending(r).valid := mulNext(r).valid && !(kill0 || kill1)
      mulPending(r).bits  := mulNext(r).bits
    }
    when(mduState === mduIdle) {
      when(mduReqFire) {
        mduState := mduRsp
        mduIdx   := issIdx0
        mduPd    := issPd0
      }
    }.elsewhen(mduState === mduRsp) {
      when(mduRespTake) {
        mduState := mduIdle
      }
    }
    when(mduKilled) {
      mduState := mduIdle
    }

    when(fpuState === fpuIdle) {
      when(fpuReqFire) {
        fpuState := fpuBusy
        fpuIdx   := issIdx0
        fpuPd    := issPd0
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake) {
        fpuState := fpuIdle
      }
    }
    when(fpuKilled) {
      fpuState := fpuIdle
    }
  }
}
