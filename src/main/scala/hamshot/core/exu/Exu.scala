package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuUpdate
import hamshot.core.rob.Completion
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.fpu.Fpu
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
  * selector over the ROB view. Completions are returned on three ports; load
  * and store completions are produced by the LSU and merged at the core top.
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

  val branchFlush       = WireDefault(false.B)
  val branchFlushIdx    = WireDefault(0.U(4.W))
  val branchFlushTarget = WireDefault(0.U(32.W))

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

  val issueEnable =
    !asyncResp && !serialAtHead && !io.lsuStoreRespHandshake

  val ageIdx = Wire(Vec(RobConfig.Depth, UInt(4.W)))
  for (i <- 0 until RobConfig.Depth) {
    ageIdx(i) := wrapAdd(head, i.U(4.W), 4)
  }

  val ctrlPrefix         = Wire(Vec(RobConfig.Depth + 1, Bool()))
  val storePrefix        = Wire(Vec(RobConfig.Depth + 1, Bool()))
  val storePendingPrefix = Wire(Vec(RobConfig.Depth + 1, Bool()))
  val serialPrefix       = Wire(Vec(RobConfig.Depth + 1, Bool()))
  val pendingPrefix      = Wire(Vec(RobConfig.Depth + 1, Bool()))
  val loadPrefix         = Wire(Vec(RobConfig.Depth + 1, Bool()))
  ctrlPrefix(0)         := false.B
  storePrefix(0)        := false.B
  storePendingPrefix(0) := false.B
  serialPrefix(0)       := false.B
  pendingPrefix(0)      := false.B
  loadPrefix(0)         := false.B

  val elig = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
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
      io.lsuMemIdle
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

  val elig2 = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    val e = rob(ageIdx(i))
    elig2(i) := elig(i) && sel0Valid && sel0Fast && !sel0Ctrl &&
      sel0Off =/= i.U(4.W) && isFast(e.info.opClass) &&
      !(e.valid &&
        (e.exc || e.info.opClass === OpClass.csr ||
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

  val mduStart = s0Mdu
  val s0Fp     = sel0Valid && e0.info.opClass === OpClass.fp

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
  io.lsuReqIdx   := sel0Idx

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

  io.comp              := comp
  io.branchFlush       := branchFlush
  io.branchFlushIdx    := branchFlushIdx
  io.branchFlushTarget := branchFlushTarget
  io.bpuUpdate         := bpuUpdate
  io.startValid        := mduStart || fpuReqFire
  io.startIdx          := sel0Idx
  io.mduIdle           := mduState === mduIdle
  io.asyncResp         := asyncResp
  io.issueCount        :=
    Cat(0.U(1.W), sel0Valid.asUInt) + Cat(0.U(1.W), sel1Valid.asUInt)
  io.branchResolved := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  io.stallDependency := issueEnable && !sel0Valid && !serialAtHead &&
    pendingPrefix(RobConfig.Depth) && io.lsuMemIdle && mduState === mduIdle
  io.stallMdu := mduState =/= mduIdle

  when(io.trapValid) {
    mduState := mduIdle
    fpuState := fpuIdle
  }.otherwise {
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
