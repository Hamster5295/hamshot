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
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass
import hamshot.utils.CoreUtils.branchTaken

class ExuIO(implicit p: HamshotParameter) extends Bundle {
  val issue     = Input(Vec(2, Valid(new IssueToken)))
  val executing = Output(Vec(2, new IssueToken))
  val active    = Output(Vec(2, Bool()))
  val operands  = Input(Vec(2, new ExecuteEntry))
  val hold      = Output(Bool())
  val slowReady = Output(Bool())
  val stallMdu  = Output(Bool())
  val draining  = Input(Bool())

  val csrFrm    = Input(UInt(3.W))
  val trapValid = Input(Bool())

  val lsuLateValid          = Input(Bool())
  val lsuStoreRespHandshake = Input(Bool())
  val lsuLoadFull           = Input(Bool())
  val lsuSync               = Input(new LsuSync)
  val lsuBypassHit          = Input(Bool())
  val lsuBypassData         = Input(UInt(32.W))

  val comp = Output(Vec(2, new Completion))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(RobConfig.IdxWidth.W))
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
  * Registered issue tokens address the PRF and payload in parallel. Execute
  * holds the pair atomically under load backpressure and while a long-latency
  * result borrows port zero. A redirect cancels the next pair, not the
  * current pair: a younger same-pair operation can only be a speculative ALU.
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

  val active =
    RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new IssueToken)))))
  val issValid0 = active(0).valid
  val issValid1 = active(1).valid
  val issIdx0   = active(0).bits.idx
  val issIdx1   = active(1).bits.idx
  val issPd0    = active(0).bits.pd
  val issPd1    = active(1).bits.pd
  for (i <- 0 until 2) io.executing(i) := active(i).bits
  io.active                            := active.map(_.valid)
  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))

  val comp = WireDefault(0.U.asTypeOf(Vec(2, new Completion)))

  val branchFlush       = WireDefault(false.B)
  val branchFlushIdx    = WireDefault(0.U(RobConfig.IdxWidth.W))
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

  val e0               = io.operands(0)
  val e1               = io.operands(1)
  val drain            = io.draining && io.lsuLateValid
  val mduRespTake      = mduState === mduRsp && mdu.io.resp.valid && !drain
  val fpuRespTake      = fpuState === fpuBusy && fpuRespValid && !drain
  val asyncResp        = mduRespTake || fpuRespTake
  val stage0IsLoad     = issValid0 && e0.info.opClass === OpClass.load
  val stage1IsLoad     = issValid1 && e1.info.opClass === OpClass.load
  val stageLoadBlocked = (stage0IsLoad || stage1IsLoad) && io.lsuLoadFull
  val stageHold        = stageLoadBlocked || asyncResp || drain
  val execEnable       = !stageHold
  val stageValid0      = issValid0 && execEnable
  val stageValid1      = issValid1 && execEnable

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
  val s0Load     = stageValid0 && e0.info.opClass === OpClass.load
  val s0Store    = stageValid0 && e0.info.opClass === OpClass.store
  val s0Mdu      = stageValid0 && e0.info.opClass === OpClass.mdu
  val s0MduFast  = s0Mdu && e0.info.funct3(2) === 0.U
  val s0MduSlow  = s0Mdu && e0.info.funct3(2) === 1.U
  val s0Fp       = stageValid0 && e0.info.opClass === OpClass.fp
  val s1Load     = stageValid1 && e1.info.opClass === OpClass.load
  val s1Store    = stageValid1 && e1.info.opClass === OpClass.store
  val lsuOnSlot1 = s1Load || s1Store

  val ctrlTarget0 = controlTarget(e0)
  val ctrlTarget1 = controlTarget(e1)
  val mispredict0 = fast0Valid && isCtrlClass(e0.info.opClass) &&
    (ctrl0 =/= e0.predTaken || (ctrl0 && ctrlTarget0 =/= e0.targetAddr))
  val mispredict1 = fast1Valid && isCtrlClass(e1.info.opClass) &&
    (ctrl1 =/= e1.predTaken || (ctrl1 && ctrlTarget1 =/= e1.targetAddr))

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
    fp.io.resp.ready    := fpuState === fpuBusy && !drain
    fp.io.flush         := io.trapValid
    fpuReqReady         := fp.io.req.ready
    fpuRespValid        := fp.io.resp.valid
    fpuRespResult       := fp.io.resp.bits.result
    fpuRespFflags       := fp.io.resp.bits.fflags
  }
  val fpuReqFire = fpStart && fpuReqReady

  def lsuReq(e: ExecuteEntry, pd: UInt): LsuReq = {
    val out = WireDefault(0.U.asTypeOf(new LsuReq))
    out.src1Val := e.src1Val
    out.src2Val := e.src2Val
    out.imm     := e.info.imm
    out.funct3  := e.info.funct3
    out.opClass := e.info.opClass
    out.pd      := pd
    out
  }

  io.lsuReqValid := s0Load || s0Store || lsuOnSlot1
  io.lsuReqIdx   := Mux(lsuOnSlot1, issIdx1, issIdx0)
  io.lsuReqEntry := Mux(lsuOnSlot1, lsuReq(e1, issPd1), lsuReq(e0, issPd0))

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).pd     := issPd0
    comp(0).result := result0
    comp(0).nextPc := nextPc0
    comp(0).taken  := ctrl0
    when(mispredict0) {
      flushNow       := true.B
      flushIdxNow    := issIdx0
      flushTargetNow := nextPc0
      flushPcNow     := e0.pc
      flushTakenNow  := ctrl0
      flushBhtNow    := e0.predBhtIndex
      flushRasNow    := e0.predRasPtr
    }
    updatePredictor(e0, ctrl0, nextPc0)
  }
  when(fast1Valid) {
    comp(1).valid  := true.B
    comp(1).idx    := issIdx1
    comp(1).pd     := issPd1
    comp(1).result := result1
    comp(1).nextPc := nextPc1
    comp(1).taken  := ctrl1
    when(mispredict1) {
      flushNow       := true.B
      flushIdxNow    := issIdx1
      flushTargetNow := nextPc1
      flushPcNow     := e1.pc
      flushTakenNow  := ctrl1
      flushBhtNow    := e1.predBhtIndex
      flushRasNow    := e1.predRasPtr
    }
    updatePredictor(e1, ctrl1, nextPc1)
  }

  // Fully store-forwarded loads complete on their slot's normal result port.
  when(s0Load && io.lsuBypassHit) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).pd     := issPd0
    comp(0).result := io.lsuBypassData
    comp(0).nextPc := e0.pc + e0.len
  }
  when(s1Load && io.lsuBypassHit) {
    comp(1).valid  := true.B
    comp(1).idx    := issIdx1
    comp(1).pd     := issPd1
    comp(1).result := io.lsuBypassData
    comp(1).nextPc := e1.pc + e1.len
  }

  // Synchronous LSU completions (store execute start or misaligned traps)
  // use the issuing slot's result port, avoiding a collision with the
  // asynchronous load-response completion port.
  def applySyncComp(port: Int, idx: UInt, pd: UInt): Unit = {
    comp(port).valid := true.B
    comp(port).idx   := idx
    comp(port).pd    := pd
    comp(port).exc   := io.lsuSync.exc
    comp(port).cause := io.lsuSync.cause
    comp(port).tval  := io.lsuSync.tval
  }
  when(io.lsuSync.valid) {
    when(lsuOnSlot1) {
      applySyncComp(1, issIdx1, issPd1)
    }.otherwise {
      applySyncComp(0, issIdx0, issPd0)
    }
  }

  when(s0MduFast) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).pd     := issPd0
    comp(0).result := mdu.io.mulFastResult
    comp(0).nextPc := e0.pc + e0.len
  }

  when(asyncResp) {
    comp(0).valid  := true.B
    comp(0).idx    := Mux(mduRespTake, mduIdx, fpuIdx)
    comp(0).pd     := Mux(mduRespTake, mduPd, fpuPd)
    comp(0).result := Mux(mduRespTake, mdu.io.resp.bits.result, fpuRespResult)
    comp(0).fflags := Mux(fpuRespTake, fpuRespFflags, 0.U)
  }

  mdu.io.req.valid   := s0MduSlow && mduState === mduIdle
  mdu.io.req.bits.op := e0.info.funct3
  mdu.io.req.bits.a  := e0.src1Val
  mdu.io.req.bits.b  := e0.src2Val
  mdu.io.resp.ready  := mduState === mduRsp && !drain
  mdu.io.flush       := io.trapValid

  val slowStarting = issValid0 &&
    ((e0.info.opClass === OpClass.mdu && e0.info.funct3(2)) ||
      e0.info.opClass === OpClass.fp)
  io.slowReady := mduState === mduIdle && fpuState === fpuIdle && !slowStarting
  io.hold      := stageHold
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
  when(flushNow) {
    branchFlush       := true.B
    branchFlushIdx    := flushIdxNow
    branchFlushTarget := flushTargetNow
    branchFlushPc     := flushPcNow
    branchFlushTaken  := flushTakenNow
    branchFlushBht    := flushBhtNow
    branchFlushRas    := flushRasNow
    branchFlushType   := flushTypeNow
  }

  when(io.trapValid || branchFlush) {
    for (a <- active) a.valid := false.B
  }.elsewhen(!stageHold)(active := io.issue)

  io.comp              := comp
  io.branchFlush       := branchFlush
  io.branchFlushIdx    := branchFlushIdx
  io.branchFlushTarget := branchFlushTarget
  io.bpuUpdate         := bpuUpdate
  io.asyncResp         := asyncResp
  io.issueCount        := PopCount(io.issue.map(_.valid))
  io.branchResolved    := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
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
        mduIdx   := issIdx0
        mduPd    := issPd0
      }
    }.elsewhen(mduState === mduRsp) {
      when(mduRespTake) {
        mduState := mduIdle
      }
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
  }
}
