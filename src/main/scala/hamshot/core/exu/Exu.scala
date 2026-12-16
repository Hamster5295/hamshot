package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuUpdate
import hamshot.core.rob.Completion
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.isa.OpClass
import hamshot.utils.CoreUtils.branchTaken
import hamshot.utils.CoreUtils.wrapAdd

class ExuIO(implicit p: HamshotParameter) extends Bundle {
  val robEntries = Input(Vec(RobConfig.Depth, new RobEntry))
  val head       = Input(UInt(4.W))

  val csrFrm    = Input(UInt(3.W))
  val trapValid = Input(Bool())

  val lsuMemIdle            = Input(Bool())
  val lsuLoadRespTake       = Input(Bool())
  val lsuStoreRespHandshake = Input(Bool())

  val comp = Output(Vec(3, new Completion))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(4.W))
  val branchFlushTarget = Output(UInt(32.W))
  val bpuUpdate         = Output(Valid(new BpuUpdate))

  val lsuReqValid = Output(Bool())
  val lsuReqIdx   = Output(UInt(4.W))

  val startValid = Output(Bool())
  val startIdx   = Output(UInt(4.W))

  val mduIdle         = Output(Bool())
  val asyncResp       = Output(Bool())
  val issueCount      = Output(UInt(2.W))
  val branchResolved  = Output(Bool())
  val stallDependency = Output(Bool())
  val stallMdu        = Output(Bool())
}

/**
  * Execution unit: dual ALU/control slots, MDU, FPU and the out-of-order issue
  * selector over the ROB view. Issue selection and execution are separated by a
  * pipeline register: the selector chooses up to two ROB entries, captures their
  * index/entry snapshot, and the ALU/MDU/FPU/load-store start logic executes
  * them on the following cycle. Async memory/MDU/FPU responses stall the
  * execution stage for that cycle so completion ports never collide.
  * Completions are returned on three ports; load and store completions are
  * produced by the LSU and merged at the core top.
  */
class Exu(implicit p: HamshotParameter) extends Module {
  val io = IO(new ExuIO)

  val rob  = io.robEntries
  val head = io.head

  val alu0 = Module(new Alu)
  val alu1 = Module(new Alu)
  val mdu  = Module(new Mdu)
  val fpu  = Module(new Fpu)

  val mduIdle  = 0.U(2.W)
  val mduReq   = 1.U(2.W)
  val mduRsp   = 2.U(2.W)
  val mduState = RegInit(mduIdle)
  val mduIdx   = RegInit(0.U(4.W))

  val fpuIdle  = 0.U(1.W)
  val fpuBusy  = 1.U(1.W)
  val fpuState = RegInit(fpuIdle)
  val fpuIdx   = RegInit(0.U(4.W))

  val issValid0 = RegInit(false.B)
  val issValid1 = RegInit(false.B)
  val issIdx0   = RegInit(0.U(4.W))
  val issIdx1   = RegInit(0.U(4.W))
  val issEntry0 = RegInit(0.U.asTypeOf(new RobEntry))
  val issEntry1 = RegInit(0.U.asTypeOf(new RobEntry))

  val pendValid0 = RegInit(false.B)
  val pendValid1 = RegInit(false.B)
  val pendIdx0   = RegInit(0.U(4.W))
  val pendIdx1   = RegInit(0.U(4.W))
  val pendLsu0   = RegInit(false.B)
  val pendMdu0   = RegInit(false.B)
  val pendFp0    = RegInit(false.B)

  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))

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

  val branchFlush       = RegInit(false.B)
  val branchFlushIdx    = RegInit(0.U(4.W))
  val branchFlushTarget = RegInit(0.U(32.W))
  val flushNow          = WireDefault(false.B)
  val flushIdxNow       = WireDefault(0.U(4.W))
  val flushTargetNow    = WireDefault(0.U(32.W))

  val headEntry      = rob(head)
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

  def sourcesReady(e: RobEntry): Bool = (!e.info.useRs1 || e.src1Ready) &&
    (!e.info.useRs2 || e.src2Ready) &&
    (!e.info.useFpRs1 || e.fpSrc1Ready) &&
    (!e.info.useFpRs2 || e.fpSrc2Ready) &&
    (!e.info.useFpRs3 || e.fpSrc3Ready)

  val mduRespTake = mduState === mduRsp && mdu.io.resp.valid
  val fpuRespTake = fpuState === fpuBusy && fpu.io.resp.valid
  val asyncResp   = io.lsuLoadRespTake || mduRespTake || fpuRespTake

  val serialAtHead = headEntry.valid && !headEntry.done &&
    !headEntry.exc &&
    (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system)

  // Execute stage (registered issue selection).
  val e0 = issEntry0
  val e1 = issEntry1

  val stage0IsLoad     = issValid0 && e0.info.opClass === OpClass.load
  val stageLoadBlocked = stage0IsLoad && (headStoreReady || !io.lsuMemIdle)
  val stageHold        =
    asyncResp || stageLoadBlocked || io.lsuStoreRespHandshake || branchFlush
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

  val (result0, nextPc0, ctrl0) =
    executeSlot(e0, alu0.io.result, branchTaken0)
  val (result1, nextPc1, ctrl1) =
    executeSlot(e1, alu1.io.result, branchTaken1)

  val fast0Valid = stageValid0 && isFast(e0.info.opClass)
  val fast1Valid = stageValid1 && isFast(e1.info.opClass)
  val s0Load     = stageValid0 && e0.info.opClass === OpClass.load
  val s0Store    = stageValid0 && e0.info.opClass === OpClass.store
  val s0Mdu      = stageValid0 && e0.info.opClass === OpClass.mdu
  val s0Fp       = stageValid0 && e0.info.opClass === OpClass.fp

  val mispredict0 = fast0Valid && isCtrlClass(e0.info.opClass) &&
    (ctrl0 =/= e0.predTaken || (ctrl0 && nextPc0 =/= e0.predTarget))
  val mispredict1 = fast1Valid && isCtrlClass(e1.info.opClass) &&
    (ctrl1 =/= e1.predTaken || (ctrl1 && nextPc1 =/= e1.predTarget))

  val mduStart = s0Mdu

  val fpRmResolved = Mux(e0.info.rm === 7.U, io.csrFrm, e0.info.rm)
  val fpStart      = s0Fp && fpuState === fpuIdle
  fpu.io.req.valid     := fpStart
  fpu.io.req.bits.op   := e0.info.fpOp
  fpu.io.req.bits.src1 := Mux(e0.info.useRs1, e0.src1Val, e0.fpSrc1Val)
  fpu.io.req.bits.src2 := e0.fpSrc2Val
  fpu.io.req.bits.src3 := e0.fpSrc3Val
  fpu.io.req.bits.rm   := fpRmResolved
  fpu.io.resp.ready    := fpuState === fpuBusy
  fpu.io.flush         := io.trapValid
  val fpuReqFire = fpu.io.req.valid && fpu.io.req.ready

  io.lsuReqValid := s0Load || s0Store
  io.lsuReqIdx   := issIdx0

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).result := result0
    comp(0).nextPc := nextPc0
    when(mispredict0) {
      flushNow       := true.B
      flushIdxNow    := issIdx0
      flushTargetNow := nextPc0
    }
    updatePredictor(e0, ctrl0, nextPc0)
  }
  when(fast1Valid) {
    comp(1).valid  := true.B
    comp(1).idx    := issIdx1
    comp(1).result := result1
    comp(1).nextPc := nextPc1
    when(mispredict1) {
      flushNow       := true.B
      flushIdxNow    := issIdx1
      flushTargetNow := nextPc1
    }
    updatePredictor(e1, ctrl1, nextPc1)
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

  // Issue selection stage.
  val pipeLsuBusy =
    (issValid0 &&
      (e0.info.opClass === OpClass.load ||
        e0.info.opClass === OpClass.store)) ||
      (issValid1 &&
        (e1.info.opClass === OpClass.load ||
          e1.info.opClass === OpClass.store)) ||
      (pendValid0 && pendLsu0)
  val pipeMduBusy =
    (issValid0 && e0.info.opClass === OpClass.mdu) || (pendValid0 && pendMdu0)
  val pipeFpBusy =
    (issValid0 && e0.info.opClass === OpClass.fp) || (pendValid0 && pendFp0)

  val issueEnable =
    !stageHold && !serialAtHead && !io.lsuStoreRespHandshake && !io.trapValid &&
      !branchFlush

  def prefixOr(v: Vec[Bool]): Vec[Bool] = {
    var p = Wire(Vec(RobConfig.Depth, Bool()))
    for (i <- 0 until RobConfig.Depth) {
      p(i) := v(i)
    }
    for (shift <- Seq(1, 2, 4, 8)) {
      val next = Wire(Vec(RobConfig.Depth, Bool()))
      for (i <- 0 until RobConfig.Depth) {
        next(i) := p(i)
        if (i >= shift) {
          next(i) := p(i) || p(i - shift)
        }
      }
      p = next
    }
    p
  }

  def prefixBefore(v: Vec[Bool]): Vec[Bool] = {
    val inclusive = prefixOr(v)
    val out       = Wire(Vec(RobConfig.Depth, Bool()))
    out(0) := false.B
    for (i <- 1 until RobConfig.Depth) {
      out(i) := inclusive(i - 1)
    }
    out
  }

  val ageIdx = Wire(Vec(RobConfig.Depth, UInt(4.W)))
  for (i <- 0 until RobConfig.Depth) {
    ageIdx(i) := wrapAdd(head, i.U(4.W), 4)
  }

  val ctrlCond         = Wire(Vec(RobConfig.Depth, Bool()))
  val storeCond        = Wire(Vec(RobConfig.Depth, Bool()))
  val storePendingCond = Wire(Vec(RobConfig.Depth, Bool()))
  val serialCond       = Wire(Vec(RobConfig.Depth, Bool()))
  val pendingCond      = Wire(Vec(RobConfig.Depth, Bool()))
  val loadCond         = Wire(Vec(RobConfig.Depth, Bool()))
  val laneBase         = Wire(Vec(RobConfig.Depth, Bool()))
  val laneFast         = Wire(Vec(RobConfig.Depth, Bool()))
  val laneCtrl         = Wire(Vec(RobConfig.Depth, Bool()))
  val laneLoad         = Wire(Vec(RobConfig.Depth, Bool()))
  val laneLsu          = Wire(Vec(RobConfig.Depth, Bool()))
  val laneMdu          = Wire(Vec(RobConfig.Depth, Bool()))
  val laneFp           = Wire(Vec(RobConfig.Depth, Bool()))
  val laneOther        = Wire(Vec(RobConfig.Depth, Bool()))

  for (i <- 0 until RobConfig.Depth) {
    val idx       = ageIdx(i)
    val e         = rob(idx)
    val cls       = e.info.opClass
    val isLoad    = cls === OpClass.load
    val isStore   = cls === OpClass.store
    val isMdu     = cls === OpClass.mdu
    val isFp      = cls === OpClass.fp
    val isFastCls = isFast(cls)
    ctrlCond(i)         := e.valid && !e.done && isCtrlClass(cls)
    storeCond(i)        := e.valid && isStore
    storePendingCond(i) := e.valid && isStore && !e.done
    serialCond(i)       := e.valid &&
      (e.exc || cls === OpClass.csr ||
        cls === OpClass.system)
    pendingCond(i) := e.valid && !e.done
    loadCond(i)    := e.valid && !e.done && isLoad

    val inIssuePipe =
      (issValid0 && idx === issIdx0) ||
        (issValid1 && idx === issIdx1) ||
        (pendValid0 && idx === pendIdx0) ||
        (pendValid1 && idx === pendIdx1)
    laneBase(i) := e.valid && !e.done && !e.issued && !inIssuePipe &&
      !e.exc && sourcesReady(e)
    laneFast(i)  := isFastCls
    laneCtrl(i)  := isCtrlClass(cls)
    laneLoad(i)  := isLoad
    laneLsu(i)   := isLoad || isStore
    laneMdu(i)   := isMdu
    laneFp(i)    := isFp
    laneOther(i) := !isFastCls && !isLoad && !isMdu && !isFp &&
      cls =/= OpClass.csr && cls =/= OpClass.system
  }

  val ctrlPrefix         = prefixBefore(ctrlCond)
  val storePrefix        = prefixBefore(storeCond)
  val storePendingPrefix = prefixBefore(storePendingCond)
  val serialPrefix       = prefixBefore(serialCond)
  val pendingPrefix      = prefixBefore(pendingCond)
  val loadPrefix         = prefixBefore(loadCond)

  val elig = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    val base        = laneBase(i)
    val fastAllowed = base && laneFast(i) && !serialPrefix(i)
    val loadAllowed = base && laneLoad(i) && !serialPrefix(i) &&
      !ctrlPrefix(i) && !storePendingPrefix(i) && !headStoreReady &&
      io.lsuMemIdle && !pipeLsuBusy
    val mduAllowed = base && laneMdu(i) && !serialPrefix(i) &&
      !ctrlPrefix(i) && !storePrefix(i) && !pendingPrefix(i) &&
      !loadPrefix(i) && mduState === mduIdle && !pipeMduBusy
    val fpAllowed = base && laneFp(i) && !serialPrefix(i) &&
      !ctrlPrefix(i) && fpuState === fpuIdle && !pipeFpBusy
    val otherAllowed = base && laneOther(i) && !serialPrefix(i)
    elig(i) := fastAllowed || loadAllowed || mduAllowed || fpAllowed ||
      otherAllowed
  }

  val eligMask  = elig.asUInt
  val sel0Valid = issueEnable && eligMask.orR
  val sel0Off   = PriorityEncoder(eligMask)
  val sel0Idx   = wrapAdd(head, sel0Off, 4)
  val sel0Fast  = laneFast(sel0Off)
  val sel0Ctrl  = laneCtrl(sel0Off)
  val sel0Lsu   = laneLsu(sel0Off)
  val sel0Mdu   = laneMdu(sel0Off)
  val sel0Fp    = laneFp(sel0Off)

  val eligFast = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    eligFast(i) := elig(i) && laneFast(i)
  }
  val eligFastMask = eligFast.asUInt
  val restFastMask = eligFastMask & (eligFastMask - 1.U)
  val sel1Valid    = sel0Valid && sel0Fast && !sel0Ctrl && restFastMask.orR
  val sel1Off      = PriorityEncoder(restFastMask)
  val sel1Idx      = wrapAdd(head, sel1Off, 4)

  val pendEntry0 = rob(pendIdx0)
  val pendEntry1 = rob(pendIdx1)

  branchFlush := false.B
  when(!io.trapValid && flushNow) {
    branchFlush       := true.B
    branchFlushIdx    := flushIdxNow
    branchFlushTarget := flushTargetNow
  }

  when(io.trapValid || branchFlush) {
    issValid0  := false.B
    issValid1  := false.B
    pendValid0 := false.B
    pendValid1 := false.B
  }.elsewhen(!stageHold) {
    issValid0 := pendValid0
    issIdx0   := pendIdx0
    issEntry0 := pendEntry0
    issValid1 := pendValid1
    issIdx1   := pendIdx1
    issEntry1 := pendEntry1

    pendValid0 := sel0Valid
    pendIdx0   := sel0Idx
    pendLsu0   := sel0Lsu
    pendMdu0   := sel0Mdu
    pendFp0    := sel0Fp
    pendValid1 := sel1Valid
    pendIdx1   := sel1Idx
  }

  io.comp              := comp
  io.branchFlush       := branchFlush
  io.branchFlushIdx    := branchFlushIdx
  io.branchFlushTarget := branchFlushTarget
  io.bpuUpdate         := bpuUpdate
  io.startValid        := mduStart || fpuReqFire
  io.startIdx          := issIdx0
  io.mduIdle           := mduState === mduIdle
  io.asyncResp         := asyncResp
  io.issueCount        :=
    Cat(0.U(1.W), (sel0Valid && !io.trapValid).asUInt) +
      Cat(0.U(1.W), (sel1Valid && !io.trapValid).asUInt)
  io.branchResolved := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  io.stallDependency := issueEnable && !sel0Valid && !serialAtHead &&
    (pendingPrefix(RobConfig.Depth - 1) || pendingCond(RobConfig.Depth - 1)) &&
    io.lsuMemIdle && mduState === mduIdle
  io.stallMdu := mduState =/= mduIdle

  when(io.trapValid) {
    mduState := mduIdle
    fpuState := fpuIdle
  }.otherwise {
    when(mduState === mduIdle) {
      when(mduStart) {
        mduState := mduReq
        mduIdx   := issIdx0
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

    when(fpuState === fpuIdle) {
      when(fpuReqFire) {
        fpuState := fpuBusy
        fpuIdx   := issIdx0
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake) {
        fpuState := fpuIdle
      }
    }
  }
}
