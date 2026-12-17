package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuUpdate
import hamshot.core.lsu.LsuReq
import hamshot.core.lsu.LsuSync
import hamshot.core.rob.BranchMetaEntry
import hamshot.core.rob.Completion
import hamshot.core.rob.DecodeEntry
import hamshot.core.rob.IssueEntry
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.isa.OpClass
import hamshot.utils.CoreUtils.branchTaken
import hamshot.utils.CoreUtils.wrapAdd

class ExuSlotState extends Bundle {
  val rs1 = UInt(5.W)
  val rs2 = UInt(5.W)
  val rs3 = UInt(5.W)

  val laneFast    = Bool()
  val laneCtrl    = Bool()
  val laneLoad    = Bool()
  val laneLsu     = Bool()
  val laneMduFast = Bool()
  val laneMduSlow = Bool()
  val laneFp      = Bool()

  val src1Mapped = Bool()
  val src2Mapped = Bool()
  val src1Tag    = UInt(RobConfig.TagWidth.W)
  val src2Tag    = UInt(RobConfig.TagWidth.W)

  val fpSrc1Mapped = Bool()
  val fpSrc2Mapped = Bool()
  val fpSrc3Mapped = Bool()
  val fpSrc1Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc2Tag    = UInt(RobConfig.TagWidth.W)
  val fpSrc3Tag    = UInt(RobConfig.TagWidth.W)
}

class ExuIO(implicit p: HamshotParameter) extends Bundle {
  val issueEntries      = Input(Vec(RobConfig.Depth, new IssueEntry))
  val serialAtHead      = Input(Bool())
  val head              = Input(UInt(RobConfig.IdxWidth.W))
  val headGeMask        = Input(UInt(RobConfig.Depth.W))
  val pendingCtrlMask   = Input(UInt(RobConfig.Depth.W))
  val pendingStoreMask  = Input(UInt(RobConfig.Depth.W))
  val pendingSerialMask = Input(UInt(RobConfig.Depth.W))

  val metaReadIdx = Output(Vec(2, UInt(RobConfig.IdxWidth.W)))
  val execMeta    = Input(Vec(2, new DecodeEntry))
  val branchMeta  = Input(Vec(2, new BranchMetaEntry))

  val intReadAddr  = Output(Vec(4, UInt(5.W)))
  val intReadHold  = Output(Bool())
  val intReadData  = Input(Vec(4, UInt(32.W)))
  val fpReadAddr   = Output(Vec(6, UInt(5.W)))
  val fpReadData   = Input(Vec(6, UInt(32.W)))
  val valReadPorts = if (p.ExtF) 10 else 4
  val valReadAddr  = Output(Vec(valReadPorts, UInt(RobConfig.IdxWidth.W)))
  val valReadData  = Input(Vec(valReadPorts, UInt(32.W)))

  val csrFrm    = Input(UInt(3.W))
  val trapValid = Input(Bool())

  val lsuMemIdle            = Input(Bool())
  val lsuLoadRespTake       = Input(Bool())
  val lsuLoadCompleteNext   = Input(Bool())
  val lsuLoadWakeBpValid    = Input(Bool())
  val lsuLoadWakeBpIdx      = Input(UInt(RobConfig.IdxWidth.W))
  val lsuLoadWakeMemValid   = Input(Bool())
  val lsuLoadWakeMemIdx     = Input(UInt(RobConfig.IdxWidth.W))
  val lsuLoadDoneValid      = Input(Bool())
  val lsuLoadDoneIdx        = Input(UInt(RobConfig.IdxWidth.W))
  val lsuLoadDoneResult     = Input(UInt(32.W))
  val lsuStoreRespHandshake = Input(Bool())
  val lsuLoadFull           = Input(Bool())
  val lsuComp               = Input(new Completion)
  val lsuSync               = Input(new LsuSync)

  val comp = Output(Vec(4, new Completion))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val branchFlushTarget = Output(UInt(32.W))
  val bpuUpdate         = Output(Valid(new BpuUpdate))

  val lsuReqValid = Output(Bool())
  val lsuReqIdx   = Output(UInt(RobConfig.IdxWidth.W))
  val lsuReqEntry = Output(new LsuReq)

  val claimMask = Output(UInt(RobConfig.Depth.W))

  val startValid = Output(Bool())
  val startIdx   = Output(UInt(RobConfig.IdxWidth.W))

  val mduIdle         = Output(Bool())
  val asyncResp       = Output(Bool())
  val issueCount      = Output(UInt(2.W))
  val branchResolved  = Output(Bool())
  val stallDependency = Output(Bool())
  val stallMdu        = Output(Bool())
  val stallStruct     = Output(Bool())
  val stallSrcEmpty   = Output(Bool())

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

  val head = io.head

  val alu0          = Module(new Alu)
  val alu1          = Module(new Alu)
  val mdu           = Module(new Mdu)
  val fpu           = if (p.ExtF) Some(Module(new Fpu)) else None
  val fpuRespValid  = WireDefault(false.B)
  val fpuRespResult = WireDefault(0.U(32.W))
  val fpuRespFflags = WireDefault(0.U(5.W))
  val fpuReqReady   = WireDefault(false.B)

  val mduIdle   = 0.U(1.W)
  val mduRsp    = 1.U(1.W)
  val mduState  = RegInit(mduIdle)
  val mduIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val mduNextPc = RegInit(0.U(32.W))

  val fpuIdle   = 0.U(1.W)
  val fpuBusy   = 1.U(1.W)
  val fpuState  = RegInit(fpuIdle)
  val fpuIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val fpuNextPc = RegInit(0.U(32.W))

  val mulP1Valid    = RegInit(false.B)
  val mulP1Idx      = RegInit(0.U(RobConfig.IdxWidth.W))
  val mulP1NextPc   = RegInit(0.U(32.W))
  val mulDoneValid  = RegInit(false.B)
  val mulDoneIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val mulDoneNextPc = RegInit(0.U(32.W))
  val mulDoneResult = RegInit(0.U(32.W))

  val flushRegValid  = RegInit(false.B)
  val flushRegIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val flushRegTarget = RegInit(0.U(32.W))
  val flushRegType   = RegInit(0.U(2.W))
  val flushRegPc     = RegInit(0.U(32.W))
  val flushRegTaken  = RegInit(false.B)
  val flushRegBht    =
    RegInit(0.U(p.Branch.Gshare.GhrWidth.W))
  val flushRegRas =
    RegInit(0.U(p.Branch.RetAddrStack.PtrWidth.W))

  val issValid0     = RegInit(false.B)
  val issValid1     = RegInit(false.B)
  val issIdx0       = RegInit(0.U(RobConfig.IdxWidth.W))
  val issIdx1       = RegInit(0.U(RobConfig.IdxWidth.W))
  val issFastValid0 = RegInit(false.B)
  val issFastValid1 = RegInit(false.B)
  val mduRespValid  = RegInit(false.B)
  val mduRespIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val issState0     = RegInit(0.U.asTypeOf(new ExuSlotState))
  val issState1     = RegInit(0.U.asTypeOf(new ExuSlotState))

  val bpuUpdate = WireDefault(0.U.asTypeOf(Valid(new BpuUpdate)))

  val comp = Wire(Vec(4, new Completion))
  for (k <- 0 until 4) {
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
    comp(k).taken  := false.B
  }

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

  def controlTarget(e: RobEntry): UInt = {
    val pcImm      = e.pc + e.info.imm
    val jalrTarget = (e.src1Val + e.info.imm) & "hfffffffe".U
    Mux(e.info.opClass === OpClass.jalr, jalrTarget, pcImm)
  }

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
      bpuUpdate.bits.isIndirect := e.info.opClass === OpClass.jalr
      bpuUpdate.bits.retAddr    := e.pc + e.len
    }

  val mduRespTake  = mduState === mduRsp && mdu.io.resp.valid
  val fpuRespTake  = fpuState === fpuBusy && fpuRespValid
  val asyncResp    = mduRespTake || fpuRespTake
  val mduAvailable = mduState === mduIdle

  val meta0 = io.execMeta(0)
  val meta1 = io.execMeta(1)
  val br0   = io.branchMeta(0)
  val br1   = io.branchMeta(1)
  val s0    = issState0
  val s1    = issState1

  val dist0 = (issIdx0 - head)(RobConfig.IdxWidth - 1, 0)
  val dist1 = (issIdx1 - head)(RobConfig.IdxWidth - 1, 0)

  def resolveSrc(
      mapped:   Bool,
      tag:      UInt,
      archData: UInt,
      valData:  UInt,
      selfDist: UInt,
  ): UInt = {
    val tagDist   = (tag - head)(RobConfig.IdxWidth - 1, 0)
    val liveOlder = tagDist < selfDist
    val mulMatch  = mapped && liveOlder && mulDoneValid && tag === mulDoneIdx
    val loadMatch = mapped && liveOlder && io.lsuLoadDoneValid &&
      tag === io.lsuLoadDoneIdx
    val active = mapped && liveOlder
    val sel1   = loadMatch || mulMatch
    val sel0   = loadMatch || (active && !mulMatch)
    val d      = Seq(archData, valData, mulDoneResult, io.lsuLoadDoneResult)
    val sel    = Cat(sel1, sel0)
    val lo     = Mux(sel(0), d(1), d(0))
    val hi     = Mux(sel(0), d(3), d(2))
    Mux(sel(1), hi, lo)
  }

  val i1Val0 = resolveSrc(
    s0.src1Mapped,
    s0.src1Tag,
    io.intReadData(0),
    io.valReadData(0),
    dist0,
  )
  val i2Val0 = resolveSrc(
    s0.src2Mapped,
    s0.src2Tag,
    io.intReadData(1),
    io.valReadData(1),
    dist0,
  )
  val i1Val1 = resolveSrc(
    s1.src1Mapped,
    s1.src1Tag,
    io.intReadData(2),
    io.valReadData(2),
    dist1,
  )
  val i2Val1 = resolveSrc(
    s1.src2Mapped,
    s1.src2Tag,
    io.intReadData(3),
    io.valReadData(3),
    dist1,
  )

  val (fp1Val0, fp2Val0, fp3Val0) =
    if (p.ExtF) {
      val v1 = resolveSrc(
        s0.fpSrc1Mapped,
        s0.fpSrc1Tag,
        io.fpReadData(0),
        io.valReadData(4),
        dist0,
      )
      val v2 = resolveSrc(
        s0.fpSrc2Mapped,
        s0.fpSrc2Tag,
        io.fpReadData(1),
        io.valReadData(5),
        dist0,
      )
      val v3 = resolveSrc(
        s0.fpSrc3Mapped,
        s0.fpSrc3Tag,
        io.fpReadData(2),
        io.valReadData(6),
        dist0,
      )
      (v1, v2, v3)
    } else {
      (0.U, 0.U, 0.U)
    }
  val (fp1Val1, fp2Val1, fp3Val1) =
    if (p.ExtF) {
      val v1 = resolveSrc(
        s1.fpSrc1Mapped,
        s1.fpSrc1Tag,
        io.fpReadData(3),
        io.valReadData(7),
        dist1,
      )
      val v2 = resolveSrc(
        s1.fpSrc2Mapped,
        s1.fpSrc2Tag,
        io.fpReadData(4),
        io.valReadData(8),
        dist1,
      )
      val v3 = resolveSrc(
        s1.fpSrc3Mapped,
        s1.fpSrc3Tag,
        io.fpReadData(5),
        io.valReadData(9),
        dist1,
      )
      (v1, v2, v3)
    } else {
      (0.U, 0.U, 0.U)
    }

  val e0 = WireDefault(0.U.asTypeOf(new RobEntry))
  e0.valid        := issValid0
  e0.pc           := meta0.pc
  e0.inst         := meta0.inst
  e0.len          := meta0.len
  e0.info         := meta0.info
  e0.src1Ready    := true.B
  e0.src1Val      := i1Val0
  e0.src2Ready    := true.B
  e0.src2Val      := i2Val0
  e0.src1Tag      := s0.src1Tag
  e0.src2Tag      := s0.src2Tag
  e0.fpSrc1Ready  := true.B
  e0.fpSrc2Ready  := true.B
  e0.fpSrc3Ready  := true.B
  e0.fpSrc1Val    := fp1Val0
  e0.fpSrc2Val    := fp2Val0
  e0.fpSrc3Val    := fp3Val0
  e0.fpSrc1Tag    := s0.fpSrc1Tag
  e0.fpSrc2Tag    := s0.fpSrc2Tag
  e0.fpSrc3Tag    := s0.fpSrc3Tag
  e0.targetAddr   := br0.predTarget
  e0.predTaken    := br0.predTaken
  e0.predBhtIndex := br0.predBhtIndex
  e0.predRasPtr   := br0.predRasPtr

  val e1 = WireDefault(0.U.asTypeOf(new RobEntry))
  e1.valid        := issValid1
  e1.pc           := meta1.pc
  e1.inst         := meta1.inst
  e1.len          := meta1.len
  e1.info         := meta1.info
  e1.src1Ready    := true.B
  e1.src1Val      := i1Val1
  e1.src2Ready    := true.B
  e1.src2Val      := i2Val1
  e1.src1Tag      := s1.src1Tag
  e1.src2Tag      := s1.src2Tag
  e1.fpSrc1Ready  := true.B
  e1.fpSrc2Ready  := true.B
  e1.fpSrc3Ready  := true.B
  e1.fpSrc1Val    := fp1Val1
  e1.fpSrc2Val    := fp2Val1
  e1.fpSrc3Val    := fp3Val1
  e1.fpSrc1Tag    := s1.fpSrc1Tag
  e1.fpSrc2Tag    := s1.fpSrc2Tag
  e1.fpSrc3Tag    := s1.fpSrc3Tag
  e1.targetAddr   := br1.predTarget
  e1.predTaken    := br1.predTaken
  e1.predBhtIndex := br1.predBhtIndex
  e1.predRasPtr   := br1.predRasPtr

  val laneFast0    = s0.laneFast
  val laneCtrl0    = s0.laneCtrl
  val laneLoad0    = s0.laneLoad
  val laneStore0   = s0.laneLsu && !s0.laneLoad
  val laneLsu0     = s0.laneLsu
  val laneMdu0     = s0.laneMduFast || s0.laneMduSlow
  val laneMduFast0 = s0.laneMduFast
  val laneMduSlow0 = s0.laneMduSlow
  val laneFp0      = s0.laneFp
  val laneFast1    = s1.laneFast
  val laneCtrl1    = s1.laneCtrl
  val laneLoad1    = s1.laneLoad
  val laneStore1   = s1.laneLsu && !s1.laneLoad
  val laneLsu1     = s1.laneLsu
  val laneMdu1     = s1.laneMduFast || s1.laneMduSlow
  val laneMduFast1 = s1.laneMduFast
  val laneMduSlow1 = s1.laneMduSlow
  val laneFp1      = s1.laneFp

  val flushDist = (flushRegIdx - head)(RobConfig.IdxWidth - 1, 0)
  val issSurv0  = !flushRegValid || dist0 <= flushDist
  val issSurv1  = !flushRegValid || dist1 <= flushDist
  val issEff0   = issValid0 && issSurv0
  val issEff1   = issValid1 && issSurv1

  val stage0IsLoad     = issValid0 && laneLoad0
  val stage1IsLoad     = issValid1 && laneLoad1
  val stageLoadBlocked = (stage0IsLoad || stage1IsLoad) && io.lsuLoadFull
  // Slow MDU results complete on slot 0's port; pause execute selection for
  // that single cycle so no fast result can collide with it.
  val mduStall    = if (!p.ExtF) mduRespTake else false.B
  val stageHold   = stageLoadBlocked || mduStall
  val execEnable  = !stageHold
  val stageValid0 = issEff0 && execEnable
  val stageValid1 = issEff1 && execEnable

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

  val fast0Valid = stageValid0 && laneFast0
  val fast1Valid = stageValid1 && laneFast1
  val s0Load     = stageValid0 && laneLoad0
  val s0Store    = stageValid0 && laneStore0
  val s0Mdu      = stageValid0 && laneMdu0
  val s0MduFast  = stageValid0 && laneMduFast0
  val s0MduSlow  = stageValid0 && laneMduSlow0
  val s0Fp       = stageValid0 && laneFp0
  val s1Load     = stageValid1 && laneLoad1
  val s1Store    = stageValid1 && laneStore1
  val lsuOnSlot1 = s1Load || s1Store

  val ctrlTarget0 = controlTarget(e0)
  val ctrlTarget1 = controlTarget(e1)
  val mispredict0 = fast0Valid && laneCtrl0 &&
    (ctrl0 =/= e0.predTaken || (ctrl0 && ctrlTarget0 =/= e0.targetAddr))
  val mispredict1 = fast1Valid && laneCtrl1 &&
    (ctrl1 =/= e1.predTaken || (ctrl1 && ctrlTarget1 =/= e1.targetAddr))

  val mduReqFire = s0MduSlow && mduState === mduIdle && mdu.io.req.ready
  val mulReqFire = s0MduFast && mduState === mduIdle && mdu.io.mulReq.ready

  val fpRmResolved = Mux(e0.info.rm === 7.U, io.csrFrm, e0.info.rm)
  val fpStart      =
    if (p.ExtF) s0Fp && fpuState === fpuIdle else false.B
  if (p.ExtF) {
    val fp = fpu.get
    fp.io.req.valid     := fpStart
    fp.io.req.bits.op   := e0.info.fpOp
    fp.io.req.bits.src1 := Mux(e0.info.useRs1, e0.src1Val, e0.fpSrc1Val)
    fp.io.req.bits.src2 := e0.fpSrc2Val
    fp.io.req.bits.src3 := e0.fpSrc3Val
    fp.io.req.bits.rm   := fpRmResolved
    fp.io.resp.ready    := fpuState === fpuBusy
    fp.io.flush         := io.trapValid
    fpuReqReady         := fp.io.req.ready
    fpuRespValid        := fp.io.resp.valid
    fpuRespResult       := fp.io.resp.bits.result
    fpuRespFflags       := fp.io.resp.bits.fflags
  }
  val fpuReqFire = fpStart && fpuReqReady

  def lsuReq(e: RobEntry): LsuReq = {
    val out = WireDefault(0.U.asTypeOf(new LsuReq))
    out.pc        := e.pc
    out.len       := e.len
    out.src1Val   := e.src1Val
    out.src2Val   := e.src2Val
    out.fpSrc2Val := e.fpSrc2Val
    out.imm       := e.info.imm
    out.funct3    := e.info.funct3
    out.opClass   := e.info.opClass
    out.useFpRs2  := e.info.useFpRs2
    out
  }

  val lsuSelSlot1 = issValid1 && laneLsu1
  io.lsuReqValid := s0Load || s0Store || lsuOnSlot1
  io.lsuReqIdx   := Mux(lsuSelSlot1, issIdx1, issIdx0)
  io.lsuReqEntry := Mux(lsuSelSlot1, lsuReq(e1), lsuReq(e0))

  // Branch/JAL next-PC is reconstructed at commit from taken + decode info;
  // only JALR and non-control instructions need the completion target.
  val compNextPc0 = Mux(
    e0.info.opClass === OpClass.jalr,
    (e0.src1Val + e0.info.imm) & "hfffffffe".U,
    e0.pc + e0.len,
  )
  val compNextPc1 = Mux(
    e1.info.opClass === OpClass.jalr,
    (e1.src1Val + e1.info.imm) & "hfffffffe".U,
    e1.pc + e1.len,
  )

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).result := result0
    comp(0).nextPc := compNextPc0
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
    comp(1).result := result1
    comp(1).nextPc := compNextPc1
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

  // Synchronous LSU completions (store execute start or misaligned traps)
  // use the issuing slot's result port, avoiding a collision with the
  // asynchronous load-response completion port.
  def applySyncComp(port: Int, idx: UInt): Unit = {
    comp(port).valid  := true.B
    comp(port).idx    := idx
    comp(port).nextPc := io.lsuSync.nextPc
    comp(port).result :=
      Mux(
        io.lsuSync.exc,
        io.lsuSync.tval,
        Mux(io.lsuSync.store, io.lsuSync.stData, io.lsuSync.nextPc),
      )
    comp(port).exc    := io.lsuSync.exc
    comp(port).cause  := io.lsuSync.cause
    comp(port).tval   := io.lsuSync.tval
    comp(port).store  := io.lsuSync.store
    comp(port).stAddr := io.lsuSync.stAddr
    comp(port).stData := io.lsuSync.stData
    comp(port).stStrb := io.lsuSync.stStrb
    comp(port).stEff  := io.lsuSync.stEff
  }
  when(io.lsuSync.valid) {
    when(lsuOnSlot1) {
      applySyncComp(1, issIdx1)
    }.otherwise {
      applySyncComp(0, issIdx0)
    }
  }

  when(mduRespTake) {
    comp(3).valid  := true.B
    comp(3).idx    := mduIdx
    comp(3).result := mdu.io.resp.bits.result
    comp(3).nextPc := mduNextPc
  }

  when(mulDoneValid) {
    comp(3).valid  := true.B
    comp(3).idx    := mulDoneIdx
    comp(3).result := mulDoneResult
    comp(3).nextPc := mulDoneNextPc
  }

  if (p.ExtF) {
    when(fpuRespTake) {
      comp(2).valid  := true.B
      comp(2).idx    := fpuIdx
      comp(2).result := fpuRespResult
      comp(2).nextPc := fpuNextPc
      comp(2).fflags := fpuRespFflags
    }
  }

  mdu.io.req.valid      := s0MduSlow && mduState === mduIdle
  mdu.io.req.bits.op    := e0.info.funct3
  mdu.io.req.bits.a     := e0.src1Val
  mdu.io.req.bits.b     := e0.src2Val
  mdu.io.resp.ready     := mduState === mduRsp
  mdu.io.mulReq.valid   := s0MduFast
  mdu.io.mulReq.bits.op := e0.info.funct3
  mdu.io.mulReq.bits.a  := e0.src1Val
  mdu.io.mulReq.bits.b  := e0.src2Val

  // Issue selection stage.
  val pipeLsuBusy =
    (issValid0 && laneLsu0) || (issValid1 && laneLsu1)
  val pipeMduBusy = (issValid0 && laneMduSlow0) ||
    (issValid1 && laneMduSlow1)
  val fastMulInPipe = mulP1Valid || mulDoneValid ||
    (issValid0 && laneMduFast0) || (issValid1 && laneMduFast1)
  val pipeFpBusy = issValid0 && laneFp0

  val issueEnable =
    !stageHold && !io.serialAtHead && !io.trapValid && !branchFlush

  def prefixOr(v: Vec[Bool]): Vec[Bool] = {
    var p = Wire(Vec(RobConfig.Depth, Bool()))
    for (i <- 0 until RobConfig.Depth) {
      p(i) := v(i)
    }
    var shift = 1
    while (shift < RobConfig.Depth) {
      val s    = shift
      val next = Wire(Vec(RobConfig.Depth, Bool()))
      for (i <- 0 until RobConfig.Depth) {
        next(i) := p(i)
        if (i >= s) {
          next(i) := p(i) || p(i - s)
        }
      }
      p = next
      shift <<= 1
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

  def completing(tag: UInt): Bool = {
    val terms = Seq(
      issFastValid0 && tag === issIdx0,
      issFastValid1 && tag === issIdx1,
      mulP1Valid && tag === mulP1Idx,
      mulDoneValid && tag === mulDoneIdx,
      mduRespValid && tag === mduRespIdx,
      io.lsuLoadWakeBpValid && tag === io.lsuLoadWakeBpIdx,
      io.lsuLoadWakeMemValid && tag === io.lsuLoadWakeMemIdx,
      io.lsuLoadDoneValid && tag === io.lsuLoadDoneIdx,
    ) ++ (if (p.ExtF) Seq(fpuRespTake && tag === fpuIdx) else Seq.empty)
    terms.reduce(_ || _)
  }

  // Compute lane conditions in physical ROB order, then rotate only the
  // 1-bit masks into age order. This avoids 16 large head-indexed ROB reads.

  val ctrlBeforeP   = Wire(Vec(RobConfig.Depth, Bool()))
  val storeBeforeP  = Wire(Vec(RobConfig.Depth, Bool()))
  val serialBeforeP = Wire(Vec(RobConfig.Depth, Bool()))
  val activeNoPipeP = Wire(Vec(RobConfig.Depth, Bool()))
  val serialCondP   = Wire(Vec(RobConfig.Depth, Bool()))
  val laneBaseP     = Wire(Vec(RobConfig.Depth, Bool()))
  val laneFastP     = Wire(Vec(RobConfig.Depth, Bool()))
  val laneCtrlP     = Wire(Vec(RobConfig.Depth, Bool()))
  val laneLoadP     = Wire(Vec(RobConfig.Depth, Bool()))
  val laneLsuP      = Wire(Vec(RobConfig.Depth, Bool()))
  val laneMduFastP  = Wire(Vec(RobConfig.Depth, Bool()))
  val laneMduSlowP  = Wire(Vec(RobConfig.Depth, Bool()))
  val laneFpP       = Wire(Vec(RobConfig.Depth, Bool()))

  val geHeadMask = io.headGeMask
  def pendingBefore(mask: UInt, j: Int): Bool = {
    val lt        = ((BigInt(1) << j) - 1).U(RobConfig.Depth.W)
    val olderMask = Mux(geHeadMask(j), geHeadMask & lt, geHeadMask | lt)
    (mask & olderMask).orR
  }

  for (j <- 0 until RobConfig.Depth) {
    val e = io.issueEntries(j)
    activeNoPipeP(j) := e.valid && !e.done && !e.issued
    serialCondP(j)   := e.valid && e.laneSerial
    ctrlBeforeP(j)   := pendingBefore(io.pendingCtrlMask, j)
    storeBeforeP(j)  := pendingBefore(io.pendingStoreMask, j)
    serialBeforeP(j) := pendingBefore(io.pendingSerialMask, j)

    val baseElig = e.valid && !e.done && !e.issued && !e.exc
    val blocked1 = baseElig && e.useRs1 && !e.src1Ready &&
      !completing(e.src1Tag)
    val blocked2 = baseElig && e.useRs2 && !e.src2Ready &&
      !completing(e.src2Tag)
    if (p.ExtF) {
      val blockedFp1 = baseElig && e.useFpRs1 && !e.fpSrc1Ready &&
        !completing(e.fpSrc1Tag)
      val blockedFp2 = baseElig && e.useFpRs2 && !e.fpSrc2Ready &&
        !completing(e.fpSrc2Tag)
      val blockedFp3 = baseElig && e.useFpRs3 && !e.fpSrc3Ready &&
        !completing(e.fpSrc3Tag)
      laneBaseP(j) := issueEnable && baseElig && !blocked1 && !blocked2 &&
        !blockedFp1 && !blockedFp2 && !blockedFp3
    } else {
      laneBaseP(j) := issueEnable && baseElig && !blocked1 && !blocked2
    }
    laneFastP(j)    := e.laneFast
    laneCtrlP(j)    := e.laneCtrl
    laneLoadP(j)    := e.laneLoad
    laneLsuP(j)     := e.laneLsu
    laneMduFastP(j) := e.laneMduFast
    laneMduSlowP(j) := e.laneMduSlow
    laneFpP(j)      := e.laneFp
  }

  val geMask = io.headGeMask

  val baseMask        = laneBaseP.asUInt
  val fastMask        = laneFastP.asUInt
  val ctrlMask        = laneCtrlP.asUInt
  val loadMask        = laneLoadP.asUInt
  val lsuMask         = laneLsuP.asUInt
  val mduFMask        = laneMduFastP.asUInt
  val mduSMask        = laneMduSlowP.asUInt
  val fpMask          = laneFpP.asUInt
  val serialOlderMask = serialBeforeP.asUInt
  val ctrlOlderMask   = ctrlBeforeP.asUInt
  val storeOlderMask  = storeBeforeP.asUInt

  val mduFastOk      = mduAvailable && !pipeMduBusy
  val mduSlowOk      = mduAvailable && !pipeMduBusy && !fastMulInPipe
  val mduMask        = mduFMask | mduSMask
  val mduAllowedMask =
    Mux(mduFastOk, mduFMask, 0.U(RobConfig.Depth.W)) |
      Mux(mduSlowOk, mduSMask, 0.U(RobConfig.Depth.W))
  val fpAllowedMask =
    if (p.ExtF) {
      Mux(
        fpuState === fpuIdle && !pipeFpBusy,
        fpMask,
        0.U(RobConfig.Depth.W),
      )
    } else {
      0.U(RobConfig.Depth.W)
    }
  val nonLoadClassMask =
    fastMask | (lsuMask & ~loadMask) |
      ((mduAllowedMask | fpAllowedMask) & ~ctrlOlderMask)
  val loadClassMask = loadMask & ~storeOlderMask & ~ctrlOlderMask
  val eligMask      =
    baseMask & ~serialOlderMask & (nonLoadClassMask | loadClassMask)

  val anyPending =
    io.issueEntries.map(e => e.valid && !e.done).reduce(_ || _)

  def lowbit4(v: UInt): UInt = {
    val b0 = v(0)
    val b1 = v(1) & ~v(0)
    val b2 = v(2) & ~(v(0) | v(1))
    val b3 = v(3) & ~(v(0) | v(1) | v(2))
    Cat(b3, b2, b1, b0)
  }

  def lowbit16(mask: UInt): UInt = {
    val g0 = lowbit4(mask(3, 0))
    val g1 = lowbit4(mask(7, 4))
    val g2 = lowbit4(mask(11, 8))
    val g3 = lowbit4(mask(15, 12))
    val a0 = mask(3, 0).orR
    val a1 = mask(7, 4).orR
    val a2 = mask(11, 8).orR
    val a3 = mask(15, 12).orR
    val f0 = a0
    val f1 = a1 & ~a0
    val f2 = a2 & ~(a0 | a1)
    val f3 = a3 & ~(a0 | a1 | a2)
    Cat(
      Mux(f3, g3, 0.U(4.W)),
      Mux(f2, g2, 0.U(4.W)),
      Mux(f1, g1, 0.U(4.W)),
      Mux(f0, g0, 0.U(4.W)),
    )
  }

  def ohToIdx4(oh: UInt): UInt = {
    val idx = Wire(Vec(4, Bool()))
    for (b <- 0 until 4) {
      idx(b) := VecInit(
        (0 until RobConfig.Depth)
          .filter(i => ((i >> b) & 1) == 1)
          .map(i => oh(i)),
      ).asUInt.orR
    }
    Cat(idx(3), idx(2), idx(1), idx(0))
  }

  def lowbit16Class(
      mask: UInt,
      clsA: UInt,
      clsB: UInt,
  ): (UInt, Bool, Bool) = {
    val m0 = mask(3, 0)
    val m1 = mask(7, 4)
    val m2 = mask(11, 8)
    val m3 = mask(15, 12)
    val g0 = lowbit4(m0)
    val g1 = lowbit4(m1)
    val g2 = lowbit4(m2)
    val g3 = lowbit4(m3)
    val a0 = m0.orR
    val a1 = m1.orR
    val a2 = m2.orR
    val a3 = m3.orR
    val f0 = a0
    val f1 = a1 && !a0
    val f2 = a2 && !(a0 || a1)
    val f3 = a3 && !(a0 || a1 || a2)
    val oh = Cat(
      Mux(f3, g3, 0.U(4.W)),
      Mux(f2, g2, 0.U(4.W)),
      Mux(f1, g1, 0.U(4.W)),
      Mux(f0, g0, 0.U(4.W)),
    )
    val ca0 = (g0 & clsA(3, 0)).orR
    val ca1 = (g1 & clsA(7, 4)).orR
    val ca2 = (g2 & clsA(11, 8)).orR
    val ca3 = (g3 & clsA(15, 12)).orR
    val cb0 = (g0 & clsB(3, 0)).orR
    val cb1 = (g1 & clsB(7, 4)).orR
    val cb2 = (g2 & clsB(11, 8)).orR
    val cb3 = (g3 & clsB(15, 12)).orR
    val ca  = (f0 && ca0) || (f1 && ca1) || (f2 && ca2) || (f3 && ca3)
    val cb  = (f0 && cb0) || (f1 && cb1) || (f2 && cb2) || (f3 && cb3)
    (oh, ca, cb)
  }

  def selectCircular(mask: UInt): (Bool, UInt, UInt) = {
    val hi    = mask & geMask
    val lo    = mask & ~geMask
    val hiAny = hi.orR
    val hiOh  = lowbit16(hi)
    val loOh  = lowbit16(lo)
    val oh    = Mux(hiAny, hiOh, loOh)
    (mask.orR, ohToIdx4(oh), oh)
  }

  def selectCircularClass(
      mask: UInt,
      clsA: UInt,
      clsB: UInt,
  ): (Bool, UInt, UInt, Bool, Bool) = {
    val hi               = mask & geMask
    val lo               = mask & ~geMask
    val hiAny            = hi.orR
    val (hiOh, hiA, hiB) = lowbit16Class(hi, clsA, clsB)
    val (loOh, loA, loB) = lowbit16Class(lo, clsA, clsB)
    val oh               = Mux(hiAny, hiOh, loOh)
    val ca               = Mux(hiAny, hiA, loA)
    val cb               = Mux(hiAny, hiB, loB)
    (mask.orR, ohToIdx4(oh), oh, ca, cb)
  }

  val (eligAny, sel0Idx, sel0Oh, sel0CtrlF, sel0LsuF) =
    selectCircularClass(eligMask, ctrlMask, lsuMask)
  val sel0Valid = eligAny
  val sel0Ctrl  = sel0CtrlF
  val sel0Lsu   = sel0LsuF

  // Slot-1 candidates do not depend on the exact slot-0 index when slot 0 is a
  // control or LSU instruction: the class block mask already excludes slot 0.
  // Select those two cases in parallel with slot 0 so slot-1 resolution does
  // not serialize two circular priority encoders.
  val fastOrLsuMask    = fastMask | lsuMask
  val sel1CtrlCandMask = eligMask & fastMask & ~ctrlMask
  val sel1LsuCandMask  = eligMask & fastMask
  val sel1RestCandMask = eligMask & fastOrLsuMask & ~sel0Oh
  val (sel1CtrlAny, sel1CtrlIdx, sel1CtrlOh) =
    selectCircular(sel1CtrlCandMask)
  val (sel1LsuAny, sel1LsuIdx, sel1LsuOh) =
    selectCircular(sel1LsuCandMask)
  val (sel1RestAny, sel1RestIdx, sel1RestOh) =
    selectCircular(sel1RestCandMask)
  val sel1Any = Mux(
    sel0Ctrl,
    sel1CtrlAny,
    Mux(sel0Lsu, sel1LsuAny, sel1RestAny),
  )
  val sel1Idx = Mux(
    sel0Ctrl,
    sel1CtrlIdx,
    Mux(sel0Lsu, sel1LsuIdx, sel1RestIdx),
  )
  val sel1Oh = Mux(
    sel0Ctrl,
    sel1CtrlOh,
    Mux(sel0Lsu, sel1LsuOh, sel1RestOh),
  )
  val sel1Valid = sel1Any

  def stateFrom(mask: UInt): ExuSlotState = {
    val st = WireDefault(0.U.asTypeOf(new ExuSlotState))
    def orTree(xs: Seq[UInt]): UInt =
      if (xs.length == 1) xs.head
      else if (xs.length <= 6) xs.reduce(_ | _)
      else {
        val grouped = xs.grouped(3).map(_.reduce(_ | _)).toSeq
        orTree(grouped)
      }
    def muxU(v: IssueEntry => UInt): UInt = {
      val terms = (0 until RobConfig.Depth).map(i =>
        Mux(mask(i), v(io.issueEntries(i)), 0.U),
      )
      orTree(terms)
    }
    def muxB(v: IssueEntry => Bool): Bool =
      muxU(e => v(e).asUInt).asBool

    st.rs1 := muxU(_.rs1)
    st.rs2 := muxU(_.rs2)
    st.rs3 := (if (p.ExtF) muxU(_.rs3) else 0.U)

    st.laneFast    := muxB(_.laneFast)
    st.laneCtrl    := muxB(_.laneCtrl)
    st.laneLoad    := muxB(_.laneLoad)
    st.laneLsu     := muxB(_.laneLsu)
    st.laneMduFast := muxB(_.laneMduFast)
    st.laneMduSlow := muxB(_.laneMduSlow)
    st.laneFp      := muxB(_.laneFp)

    st.src1Mapped := muxB(_.src1Mapped)
    st.src2Mapped := muxB(_.src2Mapped)
    st.src1Tag    := muxU(_.src1Tag)
    st.src2Tag    := muxU(_.src2Tag)

    if (p.ExtF) {
      st.fpSrc1Mapped := muxB(_.fpSrc1Mapped)
      st.fpSrc2Mapped := muxB(_.fpSrc2Mapped)
      st.fpSrc3Mapped := muxB(_.fpSrc3Mapped)
      st.fpSrc1Tag    := muxU(_.fpSrc1Tag)
      st.fpSrc2Tag    := muxU(_.fpSrc2Tag)
      st.fpSrc3Tag    := muxU(_.fpSrc3Tag)
    } else {
      st.fpSrc1Mapped := false.B
      st.fpSrc2Mapped := false.B
      st.fpSrc3Mapped := false.B
      st.fpSrc1Tag    := 0.U
      st.fpSrc2Tag    := 0.U
      st.fpSrc3Tag    := 0.U
    }
    st
  }

  val selState0 = stateFrom(sel0Oh)
  val selState1 = stateFrom(sel1Oh)

  io.metaReadIdx(0) := Mux(stageHold, issIdx0, sel0Idx)
  io.metaReadIdx(1) := Mux(stageHold, issIdx1, sel1Idx)

  io.intReadAddr(0) := selState0.rs1
  io.intReadAddr(1) := selState0.rs2
  io.intReadAddr(2) := selState1.rs1
  io.intReadAddr(3) := selState1.rs2
  io.intReadHold    := stageHold

  if (p.ExtF) {
    io.fpReadAddr(0) := Mux(stageHold, issState0.rs1, selState0.rs1)
    io.fpReadAddr(1) := Mux(stageHold, issState0.rs2, selState0.rs2)
    io.fpReadAddr(2) := Mux(stageHold, issState0.rs3, selState0.rs3)
    io.fpReadAddr(3) := Mux(stageHold, issState1.rs1, selState1.rs1)
    io.fpReadAddr(4) := Mux(stageHold, issState1.rs2, selState1.rs2)
    io.fpReadAddr(5) := Mux(stageHold, issState1.rs3, selState1.rs3)
  } else {
    io.fpReadAddr := 0.U.asTypeOf(Vec(6, UInt(5.W)))
  }

  io.valReadAddr(0) := issState0.src1Tag(RobConfig.IdxWidth - 1, 0)
  io.valReadAddr(1) := issState0.src2Tag(RobConfig.IdxWidth - 1, 0)
  io.valReadAddr(2) := issState1.src1Tag(RobConfig.IdxWidth - 1, 0)
  io.valReadAddr(3) := issState1.src2Tag(RobConfig.IdxWidth - 1, 0)
  if (p.ExtF) {
    io.valReadAddr(4) := issState0.fpSrc1Tag(RobConfig.IdxWidth - 1, 0)
    io.valReadAddr(5) := issState0.fpSrc2Tag(RobConfig.IdxWidth - 1, 0)
    io.valReadAddr(6) := issState0.fpSrc3Tag(RobConfig.IdxWidth - 1, 0)
    io.valReadAddr(7) := issState1.fpSrc1Tag(RobConfig.IdxWidth - 1, 0)
    io.valReadAddr(8) := issState1.fpSrc2Tag(RobConfig.IdxWidth - 1, 0)
    io.valReadAddr(9) := issState1.fpSrc3Tag(RobConfig.IdxWidth - 1, 0)
  }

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
  branchFlush       := flushRegValid
  branchFlushIdx    := flushRegIdx
  branchFlushTarget := flushRegTarget
  branchFlushPc     := flushRegPc
  branchFlushTaken  := flushRegTaken
  branchFlushBht    := flushRegBht
  branchFlushRas    := flushRegRas
  branchFlushType   := flushRegType

  when(io.trapValid) {
    flushRegValid := false.B
  }.otherwise {
    flushRegValid := flushNow
    when(flushNow) {
      flushRegIdx    := flushIdxNow
      flushRegTarget := flushTargetNow
      flushRegPc     := flushPcNow
      flushRegTaken  := flushTakenNow
      flushRegBht    := flushBhtNow
      flushRegRas    := flushRasNow
      flushRegType   := flushTypeNow
    }
  }

  when(!stageHold) {
    issIdx0   := sel0Idx
    issState0 := selState0
    issIdx1   := sel1Idx
    issState1 := selState1
  }
  when(io.trapValid || (branchFlush && !issSurv0)) {
    issValid0 := false.B
  }.elsewhen(!stageHold) {
    issValid0 := sel0Valid
  }
  when(io.trapValid || (branchFlush && !issSurv1)) {
    issValid1 := false.B
  }.elsewhen(!stageHold) {
    issValid1 := sel1Valid
  }
  when(io.trapValid || (branchFlush && !issSurv0)) {
    issFastValid0 := false.B
  }.elsewhen(!stageHold) {
    issFastValid0 := selState0.laneFast
  }
  when(io.trapValid || (branchFlush && !issSurv1)) {
    issFastValid1 := false.B
  }.elsewhen(!stageHold) {
    issFastValid1 := selState1.laneFast
  }

  io.claimMask         := sel0Oh | sel1Oh
  io.comp              := comp
  io.branchFlush       := branchFlush
  io.branchFlushIdx    := branchFlushIdx
  io.branchFlushTarget := branchFlushTarget
  io.bpuUpdate         := bpuUpdate
  io.startValid        := mduReqFire || fpuReqFire
  io.startIdx          := issIdx0
  io.mduIdle           := mduState === mduIdle
  io.asyncResp         := asyncResp
  io.issueCount        :=
    Cat(0.U(1.W), (sel0Valid && !io.trapValid).asUInt) +
      Cat(0.U(1.W), (sel1Valid && !io.trapValid).asUInt)
  io.branchResolved := (fast0Valid && laneCtrl0) ||
    (fast1Valid && laneCtrl1)
  io.stallDependency := issueEnable && !sel0Valid && !io.serialAtHead &&
    anyPending && io.lsuMemIdle && mduState === mduIdle
  io.stallMdu := mduState =/= mduIdle
  val baseAny = laneBaseP.asUInt.orR
  io.stallStruct         := issueEnable && !sel0Valid && baseAny
  io.stallSrcEmpty       := issueEnable && !sel0Valid && !baseAny
  io.issue0              := sel0Valid
  io.issue1              := sel1Valid
  io.stallStageLoad      := stageLoadBlocked
  io.stallStageAsync     := asyncResp
  io.stallStageStore     := io.lsuStoreRespHandshake
  io.branchFlushKind     := branchFlushType
  io.branchFlushPc       := branchFlushPc
  io.branchFlushTaken    := branchFlushTaken
  io.branchFlushBhtIndex := branchFlushBht
  io.branchFlushRasPtr   := branchFlushRas

  when(io.trapValid) {
    mduState     := mduIdle
    fpuState     := fpuIdle
    mulP1Valid   := false.B
    mulDoneValid := false.B
    mduRespValid := false.B
  }.otherwise {
    mduRespValid := mdu.io.respSoon
    mduRespIdx   := Mux(mduReqFire, issIdx0, mduIdx)
    mulP1Valid   := mulReqFire
    when(mulReqFire) {
      mulP1Idx    := issIdx0
      mulP1NextPc := e0.pc + e0.len
    }
    mulDoneValid  := mulP1Valid
    mulDoneResult := mdu.io.mulFastResult
    when(mulP1Valid) {
      mulDoneIdx    := mulP1Idx
      mulDoneNextPc := mulP1NextPc
    }
    when(mduState === mduIdle) {
      when(mduReqFire) {
        mduState  := mduRsp
        mduIdx    := issIdx0
        mduNextPc := e0.pc + e0.len
      }
    }.elsewhen(mduState === mduRsp) {
      when(mduRespTake) {
        mduState := mduIdle
      }
    }

    when(fpuState === fpuIdle) {
      when(fpuReqFire) {
        fpuState  := fpuBusy
        fpuIdx    := issIdx0
        fpuNextPc := e0.pc + e0.len
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake) {
        fpuState := fpuIdle
      }
    }
  }
}
