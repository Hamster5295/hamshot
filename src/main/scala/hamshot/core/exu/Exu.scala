package hamshot.core.exu

import chisel3._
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
  val wbBypass  = Output(Vec(3, Valid(new RegWrite)))
  val exBypass  = Output(Vec(2, Valid(new RegWrite)))
  val hold      = Output(Bool())
  val slowReady = Output(Bool())
  val stallMdu  = Output(Bool())

  val csrFrm    = Input(UInt(3.W))
  val trapValid = Input(Bool())

  val lsuStoreRespHandshake = Input(Bool())
  val lsuLoadFull           = Input(Bool())
  val lsuSync               = Input(new LsuSync)
  val lsuBypassHit          = Input(Bool())
  val lsuBypassData         = Input(UInt(32.W))
  val lsuComp               = Input(new Completion)

  val comp = Output(Vec(3, new Completion))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val branchFlushSeq    = Output(UInt((RobConfig.IdxWidth + 1).W))
  val branchFlushTarget = Output(UInt(32.W))
  val bpuUpdate         = Output(Valid(new BpuUpdate))

  val lsuReqValid = Output(Bool())
  val lsuReqIdx   = Output(UInt(RobConfig.IdxWidth.W))
  val lsuReqEntry = Output(new LsuReq)

  val asyncResp           = Output(Bool())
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
  * Issue tokens first enter RR, where Rob reads the PRF and decoded payload.
  * Operand values are registered before the ALU/LSU stage. EX results and
  * asynchronous load/slow results enter a two-entry WB register; only WB
  * drives ROB completion and the PRF. A fixed-latency producer wakes consumers
  * while it leaves RR, and its EX result is forwarded into the next RR read.
  * Load/SQ forwarding and exceptions never enter the issue-select cone.
  */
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

  // Registered RR token, registered EX operand snapshot, registered WB.
  val rr = RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new IssueToken)))))
  val ex = RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new ExecuteEntry)))))
  val exIdxReg = RegInit(VecInit(Seq.fill(2)(0.U(RobConfig.IdxWidth.W))))
  val exSeqReg =
    RegInit(VecInit(Seq.fill(2)(0.U((RobConfig.IdxWidth + 1).W))))
  val exPdReg    = RegInit(VecInit(Seq.fill(2)(0.U(p.PhysWidth.W))))
  val exLoadReg  = RegInit(VecInit(Seq.fill(2)(false.B)))
  val exStoreReg = RegInit(VecInit(Seq.fill(2)(false.B)))
  val wb    = RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new Completion)))))
  val lsuWb = RegInit(0.U.asTypeOf(Valid(new Completion)))

  for (i <- 0 until 2) io.executing(i) := rr(i).bits
  io.active                            := rr.map(_.valid)
  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))
  val compNext  =
    WireDefault(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new Completion)))))

  val branchFlush    = WireDefault(false.B)
  val branchFlushIdx = WireDefault(0.U(RobConfig.IdxWidth.W))
  val branchFlushSeq =
    WireDefault(0.U((RobConfig.IdxWidth + 1).W))
  val branchFlushTarget = WireDefault(0.U(32.W))
  val branchFlushType   = WireDefault(0.U(2.W))
  val branchFlushPc     = WireDefault(0.U(32.W))
  val branchFlushTaken  = WireDefault(false.B)
  val branchFlushBht    = WireDefault(0.U(p.Branch.Gshare.GhrWidth.W))
  val branchFlushRas    =
    WireDefault(0.U(p.Branch.RetAddrStack.PtrWidth.W))
  val flushNow       = WireDefault(false.B)
  val flushIdxNow    = WireDefault(0.U(RobConfig.IdxWidth.W))
  val flushTargetNow = WireDefault(0.U(32.W))
  val flushPcNow     = WireDefault(0.U(32.W))
  val flushTakenNow  = WireDefault(false.B)
  val flushBhtNow    = WireDefault(0.U(p.Branch.Gshare.GhrWidth.W))
  val flushRasNow    =
    WireDefault(0.U(p.Branch.RetAddrStack.PtrWidth.W))

  def isFast(op: OpClass.Type): Bool =
    op === OpClass.alu || op === OpClass.lui || op === OpClass.auipc ||
      op === OpClass.jal || op === OpClass.jalr || op === OpClass.branch

  def isCtrlClass(op: OpClass.Type): Bool =
    op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr

  def controlTarget(e: ExecuteEntry): UInt = {
    val pcImm      = e.pc + e.info.imm
    val jalrTarget = (e.src1Val + e.info.imm) & "hfffffffe".U
    Mux(e.info.opClass === OpClass.jalr, jalrTarget, pcImm)
  }

  def executeSlot(
      e:      ExecuteEntry,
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

  def updatePredictor(e: ExecuteEntry, taken: Bool, nextPc: UInt): Unit =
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
      bpuUpdate.bits.isIndirect := e.info.opClass === OpClass.jalr
      bpuUpdate.bits.retAddr    := e.pc + e.len
    }

  val e0 = ex(0).bits
  val e1 = ex(1).bits
  def exIdx(i: Int): UInt = exIdxReg(i)
  def exPd(i:  Int): UInt = exPdReg(i)
  val mduRespTake = mduState === mduRsp && mdu.io.resp.valid
  val fpuRespTake = fpuState === fpuBusy && fpuRespValid
  val asyncResp = mduRespTake || fpuRespTake
  val stage0IsLoad = ex(0).valid && exLoadReg(0)
  val stage1IsLoad = ex(1).valid && exLoadReg(1)
  val stageLoadBlocked = (stage0IsLoad || stage1IsLoad) && io.lsuLoadFull
  // A result arriving from outside the execute lanes uses the WB register
  // while EX stays frozen, so writeback never needs a third write port.
  val responseHold = asyncResp
  val stageHold    = stageLoadBlocked || responseHold
  val execEnable   = !stageHold
  val stageValid0  = ex(0).valid && execEnable
  val stageValid1  = ex(1).valid && execEnable
  // Memory lanes decode their own hold condition directly so the LSU request
  // path does not pass through the combined stage-hold cone.
  def memLoadValid(i: Int): Bool = {
    val e = if (i == 0) e0 else e1
    ex(i).valid && e.info.opClass === OpClass.load && !responseHold &&
    !io.lsuLoadFull
  }
  def memStoreValid(i: Int): Bool = {
    val e = if (i == 0) e0 else e1
    ex(i).valid && e.info.opClass === OpClass.store && !responseHold
  }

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

  val fast0Valid = stageValid0 && isFast(e0.info.opClass)
  val fast1Valid = stageValid1 && isFast(e1.info.opClass)
  val s0Load     = memLoadValid(0)
  val s0Store    = memStoreValid(0)
  val s0Mdu      = stageValid0 && e0.info.opClass === OpClass.mdu
  val s0Fp       = stageValid0 && e0.info.opClass === OpClass.fp
  val s1Load     = memLoadValid(1)
  val s1Store    = memStoreValid(1)
  val lsuOnSlot1 = s1Load || s1Store

  val ctrlTarget0 = controlTarget(e0)
  val ctrlTarget1 = controlTarget(e1)
  val mispredict0 = fast0Valid && isCtrlClass(e0.info.opClass) &&
    (ctrl0 =/= e0.predTaken || (ctrl0 && ctrlTarget0 =/= e0.targetAddr))
  val mispredict1 = fast1Valid && isCtrlClass(e1.info.opClass) &&
    (ctrl1 =/= e1.predTaken || (ctrl1 && ctrlTarget1 =/= e1.targetAddr))

  val mduReqFire = s0Mdu && mduState === mduIdle && mdu.io.req.ready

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
    fp.io.resp.ready    := fpuState === fpuBusy
    fp.io.flush         := io.trapValid
    fpuReqReady         := fp.io.req.ready
    fpuRespValid        := fp.io.resp.valid
    fpuRespResult       := fp.io.resp.bits.result
    fpuRespFflags       := fp.io.resp.bits.fflags
  }
  val fpuReqFire = fpStart && fpuReqReady

  def lsuReq(e: ExecuteEntry, load: Bool, store: Bool): LsuReq = {
    val out = WireDefault(0.U.asTypeOf(new LsuReq))
    out.src1Val := e.src1Val
    out.src2Val := e.src2Val
    out.imm     := e.info.imm
    out.funct3  := e.info.funct3
    out.isLoad  := load
    out.isStore := store
    out.pd      := 0.U
    out
  }

  io.lsuReqValid := s0Load || s0Store || lsuOnSlot1
  io.lsuReqIdx   := Mux(lsuOnSlot1, exIdx(1), exIdx(0))
  io.lsuReqEntry := Mux(
    lsuOnSlot1,
    lsuReq(e1, exLoadReg(1), exStoreReg(1)),
    lsuReq(e0, exLoadReg(0), exStoreReg(0)),
  )
  io.lsuReqEntry.pd := Mux(lsuOnSlot1, exPd(1), exPd(0))

  for (i <- 0 until 2) {
    val fastBypass = if (i == 0) fast0Valid else fast1Valid
    io.exBypass(i).valid     := fastBypass && exPd(i).orR
    io.exBypass(i).bits.addr := exPd(i)
    io.exBypass(i).bits.data := (if (i == 0) result0 else result1)
  }

  // Lane completion snapshot before registering into WB.
  def laneComp(i: Int): Valid[Completion] = {
    val out    = WireDefault(0.U.asTypeOf(Valid(new Completion)))
    val c      = out.bits
    val idx    = exIdx(i)
    val e      = if (i == 0) e0 else e1
    val fast   = if (i == 0) fast0Valid else fast1Valid
    val load   = if (i == 0) s0Load else s1Load
    val store  = if (i == 0) s0Store else s1Store
    val result = if (i == 0) result0 else result1
    val nextPc = if (i == 0) nextPc0 else nextPc1
    val ctrl   = if (i == 0) ctrl0 else ctrl1
    c.idx := idx
    c.pd  := exPd(i)
    when(fast) {
      out.valid := true.B
      c.result  := result
      c.nextPc  := nextPc
      c.taken   := ctrl
      if (i == 0) {
        updatePredictor(e, ctrl, nextPc)
      }
    }
    when(load && io.lsuBypassHit) {
      out.valid := true.B
      c.result  := io.lsuBypassData
    }
    val syncOwner = if (i == 1) lsuOnSlot1 else !lsuOnSlot1
    when(io.lsuSync.valid && (load || store) && syncOwner) {
      out.valid := true.B
      c.exc     := io.lsuSync.exc
      c.cause   := io.lsuSync.cause
      c.tval    := io.lsuSync.tval
    }
    out
  }
  val lane0 = laneComp(0)
  val lane1 = laneComp(1)

  val slowComp = WireDefault(0.U.asTypeOf(new Completion))
  slowComp.valid  := asyncResp
  slowComp.idx    := Mux(mduRespTake, mduIdx, fpuIdx)
  slowComp.pd     := Mux(mduRespTake, mduPd, fpuPd)
  slowComp.result := Mux(mduRespTake, mdu.io.resp.bits.result, fpuRespResult)
  slowComp.fflags := Mux(fpuRespTake, fpuRespFflags, 0.U)

  val flushTypeNow = Mux(
    mispredict1,
    Mux(
      e1.info.opClass === OpClass.branch,
      0.U(2.W),
      Mux(e1.info.opClass === OpClass.jal, 1.U(2.W), 2.U(2.W)),
    ),
    Mux(
      e0.info.opClass === OpClass.branch,
      0.U(2.W),
      Mux(e0.info.opClass === OpClass.jal, 1.U(2.W), 2.U(2.W)),
    ),
  )
  when(mispredict0) {
    flushNow       := true.B
    flushIdxNow    := exIdx(0)
    flushTargetNow := nextPc0
    flushPcNow     := e0.pc
    flushTakenNow  := ctrl0
    flushBhtNow    := e0.predBhtIndex
    flushRasNow    := e0.predRasPtr
  }
  when(mispredict1) {
    flushNow       := true.B
    flushIdxNow    := exIdx(1)
    flushTargetNow := nextPc1
    flushPcNow     := e1.pc
    flushTakenNow  := ctrl1
    flushBhtNow    := e1.predBhtIndex
    flushRasNow    := e1.predRasPtr
  }
  val flushOutValid = RegInit(false.B)
  val flushOutIdx   = RegInit(0.U(RobConfig.IdxWidth.W))
  val flushOutSeq   =
    RegInit(0.U((RobConfig.IdxWidth + 1).W))
  val flushOutTarget = RegInit(0.U(32.W))
  val flushOutPc     = RegInit(0.U(32.W))
  val flushOutTaken  = RegInit(false.B)
  val flushOutBht    = RegInit(0.U(p.Branch.Gshare.GhrWidth.W))
  val flushOutRas    = RegInit(0.U(p.Branch.RetAddrStack.PtrWidth.W))
  val flushOutType   = RegInit(0.U(2.W))
  flushOutValid := flushNow && !io.trapValid
  when(flushNow) {
    flushOutIdx    := flushIdxNow
    flushOutSeq    := Mux(mispredict1, exSeqReg(1), exSeqReg(0))
    flushOutTarget := flushTargetNow
    flushOutPc     := flushPcNow
    flushOutTaken  := flushTakenNow
    flushOutBht    := flushBhtNow
    flushOutRas    := flushRasNow
    flushOutType   := flushTypeNow
  }
  when(flushOutValid) {
    branchFlush       := true.B
    branchFlushIdx    := flushOutIdx
    branchFlushSeq    := flushOutSeq
    branchFlushTarget := flushOutTarget
    branchFlushPc     := flushOutPc
    branchFlushTaken  := flushOutTaken
    branchFlushBht    := flushOutBht
    branchFlushRas    := flushOutRas
    branchFlushType   := flushOutType
  }

  // A branch redirect kills only a younger same-pair lane.
  when(io.trapValid) {
    // Flush everything in this cycle.
  }.elsewhen(asyncResp) {
    compNext(0).valid := true.B
    compNext(0).bits  := slowComp
  }.otherwise {
    // Preserve a branch's own completion on the redirect edge; drop only a
    // younger same-pair lane. Sequence numbers are half-window older/younger
    // discriminators (difference msb clear means same or older).
    val branchSeq = Mux(mispredict1, exSeqReg(1), exSeqReg(0))
    val keep0     =
      !flushNow || !(branchSeq - exSeqReg(0))(RobConfig.IdxWidth)
    val keep1 =
      !flushNow || !(branchSeq - exSeqReg(1))(RobConfig.IdxWidth)
    compNext(0).valid := lane0.valid && keep0
    compNext(0).bits  := lane0.bits
    compNext(1).valid := lane1.valid && keep1
    compNext(1).bits  := lane1.bits
  }

  mdu.io.req.valid   := s0Mdu && mduState === mduIdle
  mdu.io.req.bits.op := e0.info.funct3
  mdu.io.req.bits.a  := e0.src1Val
  mdu.io.req.bits.b  := e0.src2Val
  mdu.io.resp.ready  := mduState === mduRsp
  mdu.io.flush       := io.trapValid

  val slowStarting = ex(0).valid &&
    (e0.info.opClass === OpClass.mdu || e0.info.opClass === OpClass.fp)
  val slowInRr = (0 until 2).map(i => rr(i).valid && rr(i).bits.slow).reduce(
    _ || _,
  )
  io.slowReady := mduState === mduIdle && fpuState === fpuIdle &&
    !slowStarting && !slowInRr
  io.hold := stageHold

  // Pipeline registers.
  val wbNext = Wire(Vec(2, Valid(new Completion)))
  for (i <- 0 until 2) {
    wbNext(i).valid := compNext(i).valid && !io.trapValid
    wbNext(i).bits  := compNext(i).bits
  }
  wb          := wbNext
  lsuWb.valid := io.lsuComp.valid && !io.trapValid
  lsuWb.bits  := io.lsuComp
  when(io.trapValid) {
    for (i <- 0 until 2) { rr(i).valid := false.B; ex(i).valid := false.B }
  }.elsewhen(flushNow) {
    // Preserve older RR/issue instructions and kill younger ones. Sequence
    // numbers discriminate age within the live ROB window without the head.
    val branchSeq = Mux(mispredict1, exSeqReg(1), exSeqReg(0))
    for (i <- 0 until 2) {
      val rrDiff = branchSeq - rr(i).bits.seq
      val older  = rr(i).valid && rrDiff =/= 0.U &&
        !rrDiff(RobConfig.IdxWidth)
      ex(i).valid := older
      when(older) {
        ex(i).bits    := io.operands(i)
        exIdxReg(i)   := rr(i).bits.idx
        exSeqReg(i)   := rr(i).bits.seq
        exPdReg(i)    := rr(i).bits.pd
        exLoadReg(i)  := io.operands(i).info.opClass === OpClass.load
        exStoreReg(i) := io.operands(i).info.opClass === OpClass.store
      }
      val issueDiff  = branchSeq - io.issue(i).bits.seq
      val issueOlder = io.issue(i).valid && issueDiff =/= 0.U &&
        !issueDiff(RobConfig.IdxWidth)
      rr(i).valid := issueOlder
      rr(i).bits  := io.issue(i).bits
    }
  }.elsewhen(!stageHold) {
    rr := io.issue
    for (i <- 0 until 2) {
      ex(i).valid := rr(i).valid
      when(rr(i).valid) {
        ex(i).bits    := io.operands(i)
        exIdxReg(i)   := rr(i).bits.idx
        exSeqReg(i)   := rr(i).bits.seq
        exPdReg(i)    := rr(i).bits.pd
        exLoadReg(i)  := io.operands(i).info.opClass === OpClass.load
        exStoreReg(i) := io.operands(i).info.opClass === OpClass.store
      }
    }
  }

  for (i <- 0 until 2) {
    io.comp(i)       := wb(i).bits
    io.comp(i).valid := wb(i).valid
  }
  io.comp(2)       := lsuWb.bits
  io.comp(2).valid := lsuWb.valid
  for (i <- 0 until 2) {
    io.wbBypass(i).valid := wb(i).valid && !wb(i).bits.exc && wb(i).bits.pd.orR
    io.wbBypass(i).bits.addr := wb(i).bits.pd
    io.wbBypass(i).bits.data := wb(i).bits.result
  }
  io.wbBypass(2).valid := lsuWb.valid && !lsuWb.bits.exc && lsuWb.bits.pd.orR
  io.wbBypass(2).bits.addr := lsuWb.bits.pd
  io.wbBypass(2).bits.data := lsuWb.bits.result
  io.branchFlush           := branchFlush
  io.branchFlushIdx        := branchFlushIdx
  io.branchFlushSeq        := branchFlushSeq
  io.branchFlushTarget     := branchFlushTarget
  io.bpuUpdate             := bpuUpdate
  io.asyncResp             := asyncResp
  io.issueCount            := PopCount(io.issue.map(_.valid))
  io.branchResolved        := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  io.stallMdu            := mduState =/= mduIdle
  io.issue0              := io.issue(0).valid
  io.issue1              := io.issue(1).valid
  io.stallStageLoad      := stageLoadBlocked
  io.stallStageAsync     := asyncResp
  io.stallStageStore     := io.lsuStoreRespHandshake
  io.branchFlushKind     := branchFlushType
  io.branchFlushPc       := branchFlushPc
  io.branchFlushTaken    := branchFlushTaken
  io.branchFlushBhtIndex := branchFlushBht
  io.branchFlushRasPtr   := branchFlushRas
  when(io.trapValid) {
    mduState := mduIdle
    fpuState := fpuIdle
  }.otherwise {
    when(mduState === mduIdle) {
      when(mduReqFire) {
        mduState := mduRsp
        mduIdx   := exIdx(0)
        mduPd    := exPd(0)
      }
    }.elsewhen(mduState === mduRsp) {
      when(mduRespTake)(mduState := mduIdle)
    }

    when(fpuState === fpuIdle) {
      when(fpuReqFire) {
        fpuState := fpuBusy
        fpuIdx   := exIdx(0)
        fpuPd    := exPd(0)
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake)(fpuState := fpuIdle)
    }
  }
}
