package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.frontend.BpuUpdate
import hamshot.core.lsu.LsuReq
import hamshot.core.lsu.LsuSync
import hamshot.core.rob.Completion
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.isa.OpClass
import hamshot.utils.CoreUtils.branchTaken
import hamshot.utils.CoreUtils.wrapAdd

class ExuIO(implicit p: HamshotParameter) extends Bundle {
  val robEntries = Input(Vec(RobConfig.Depth, new RobEntry))
  val head       = Input(UInt(RobConfig.IdxWidth.W))

  val csrFrm    = Input(UInt(3.W))
  val trapValid = Input(Bool())

  val lsuMemIdle            = Input(Bool())
  val lsuLoadRespTake       = Input(Bool())
  val lsuLoadCompleteNext   = Input(Bool())
  val lsuLateValid          = Input(Bool())
  val lsuLateIdx            = Input(UInt(RobConfig.IdxWidth.W))
  val lsuLateData           = Input(UInt(32.W))
  val lsuStoreRespHandshake = Input(Bool())
  val lsuLoadFull           = Input(Bool())
  val lsuComp               = Input(new Completion)
  val lsuSync               = Input(new LsuSync)
  val lsuBypassHit          = Input(Bool())
  val lsuBypassData         = Input(UInt(32.W))

  val comp = Output(Vec(4, new Completion))

  val branchFlush       = Output(Bool())
  val branchFlushIdx    = Output(UInt(RobConfig.IdxWidth.W))
  val branchFlushTarget = Output(UInt(32.W))
  val bpuUpdate         = Output(Valid(new BpuUpdate))

  val lsuReqValid = Output(Bool())
  val lsuReqIdx   = Output(UInt(RobConfig.IdxWidth.W))
  val lsuReqEntry = Output(new LsuReq)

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

  val rob  = io.robEntries
  val head = io.head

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

  val fpuIdle  = 0.U(1.W)
  val fpuBusy  = 1.U(1.W)
  val fpuState = RegInit(fpuIdle)
  val fpuIdx   = RegInit(0.U(RobConfig.IdxWidth.W))

  val issValid0 = RegInit(false.B)
  val issValid1 = RegInit(false.B)
  val issIdx0   = RegInit(0.U(RobConfig.IdxWidth.W))
  val issIdx1   = RegInit(0.U(RobConfig.IdxWidth.W))
  val issEntry0 = RegInit(0.U.asTypeOf(new RobEntry))
  val issEntry1 = RegInit(0.U.asTypeOf(new RobEntry))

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

  val headEntry = rob(head)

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

  def sourcesReady(e: RobEntry): Bool = {
    val intReady = (!e.info.useRs1 || e.src1Ready) &&
      (!e.info.useRs2 || e.src2Ready)
    if (p.ExtF) {
      intReady && (!e.info.useFpRs1 || e.fpSrc1Ready) &&
      (!e.info.useFpRs2 || e.fpSrc2Ready) &&
      (!e.info.useFpRs3 || e.fpSrc3Ready)
    } else {
      intReady
    }
  }

  val mduRespTake  = mduState === mduRsp && mdu.io.resp.valid
  val fpuRespTake  = fpuState === fpuBusy && fpuRespValid
  val asyncResp    = mduRespTake || fpuRespTake
  val mduAvailable = mduState === mduIdle

  val serialAtHead = headEntry.valid && !headEntry.done &&
    !headEntry.exc &&
    (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system)

  // Forward this cycle's completions into the captured operand snapshot so a
  // dependent instruction can execute immediately after its producer.
  def applyComp(in: RobEntry): RobEntry = {
    val out = WireDefault(in)
    if (!p.ExtF) {
      val hV = Wire(Vec(3, Bool()))
      val hI = Wire(Vec(3, UInt(RobConfig.IdxWidth.W)))
      val hD = Wire(Vec(3, UInt(32.W)))
      hV(0) := comp(0).valid && !comp(0).exc
      hV(1) := comp(1).valid && !comp(1).exc
      hV(2) := io.lsuComp.valid && !io.lsuComp.exc
      hI(0) := comp(0).idx
      hI(1) := comp(1).idx
      hI(2) := io.lsuComp.idx
      hD(0) := comp(0).result
      hD(1) := comp(1).result
      hD(2) := io.lsuComp.result
      def selSrc(ready: Bool, tag: UInt): (Bool, UInt) = {
        val m0 = hV(0) && !ready && tag === hI(0)
        val m1 = hV(1) && !ready && tag === hI(1)
        val m2 = hV(2) && !ready && tag === hI(2)
        val s  = Mux(
          m2,
          3.U(2.W),
          Mux(m1, 2.U(2.W), Mux(m0, 1.U(2.W), 0.U(2.W))),
        )
        val v = Mux(
          s(1),
          Mux(s(0), hD(2), hD(1)),
          Mux(s(0), hD(0), 0.U(32.W)),
        )
        (ready || (s =/= 0.U), v)
      }
      val (r1, v1) = selSrc(in.src1Ready, in.src1Tag)
      val (r2, v2) = selSrc(in.src2Ready, in.src2Tag)
      out.src1Ready := r1
      out.src1Val   := Mux(r1 && !in.src1Ready, v1, in.src1Val)
      out.src2Ready := r2
      out.src2Val   := Mux(r2 && !in.src2Ready, v2, in.src2Val)
    } else {
      val cValid = Wire(Vec(5, Bool()))
      val cIdx   = Wire(Vec(5, UInt(RobConfig.IdxWidth.W)))
      val cRes   = Wire(Vec(5, UInt(32.W)))
      for (k <- 0 until 4) {
        cValid(k) := comp(k).valid && !comp(k).exc
        cIdx(k)   := comp(k).idx
        cRes(k)   := comp(k).result
      }
      cValid(4) := io.lsuComp.valid && !io.lsuComp.exc
      cIdx(4)   := io.lsuComp.idx
      cRes(4)   := io.lsuComp.result
      for (k <- 0 until 5) {
        when(cValid(k)) {
          when(!in.src1Ready && in.src1Tag === cIdx(k)) {
            out.src1Ready := true.B
            out.src1Val   := cRes(k)
          }
          when(!in.src2Ready && in.src2Tag === cIdx(k)) {
            out.src2Ready := true.B
            out.src2Val   := cRes(k)
          }
          when(!in.fpSrc1Ready && in.fpSrc1Tag === cIdx(k)) {
            out.fpSrc1Ready := true.B
            out.fpSrc1Val   := cRes(k)
          }
          when(!in.fpSrc2Ready && in.fpSrc2Tag === cIdx(k)) {
            out.fpSrc2Ready := true.B
            out.fpSrc2Val   := cRes(k)
          }
          when(!in.fpSrc3Ready && in.fpSrc3Tag === cIdx(k)) {
            out.fpSrc3Ready := true.B
            out.fpSrc3Val   := cRes(k)
          }
        }
      }
      out
    }
    out
  }

  // A direct load completing next cycle can be forwarded into the execute
  // stage of a dependent instruction selected speculatively this cycle.
  def applyLsuResp(in: RobEntry): RobEntry = {
    val out = WireDefault(in)
    val cv  = io.lsuLateValid
    when(cv) {
      when(!in.src1Ready && in.src1Tag === io.lsuLateIdx) {
        out.src1Ready := true.B
        out.src1Val   := io.lsuLateData
      }
      when(!in.src2Ready && in.src2Tag === io.lsuLateIdx) {
        out.src2Ready := true.B
        out.src2Val   := io.lsuLateData
      }
      if (p.ExtF) {
        when(!in.fpSrc1Ready && in.fpSrc1Tag === io.lsuLateIdx) {
          out.fpSrc1Ready := true.B
          out.fpSrc1Val   := io.lsuLateData
        }
        when(!in.fpSrc2Ready && in.fpSrc2Tag === io.lsuLateIdx) {
          out.fpSrc2Ready := true.B
          out.fpSrc2Val   := io.lsuLateData
        }
        when(!in.fpSrc3Ready && in.fpSrc3Tag === io.lsuLateIdx) {
          out.fpSrc3Ready := true.B
          out.fpSrc3Val   := io.lsuLateData
        }
      }
    }
    out
  }

  val e0Raw     = applyLsuResp(issEntry0)
  val e1Raw     = applyLsuResp(issEntry1)
  val lane1Ctrl = issValid1 && isCtrlClass(e1Raw.info.opClass)
  val ctrlEntry = rob(Mux(lane1Ctrl, issIdx1, issIdx0))
  val e0        = WireDefault(e0Raw)
  val e1        = WireDefault(e1Raw)
  for (e <- Seq(e0, e1)) {
    e.targetAddr   := ctrlEntry.targetAddr
    e.predTaken    := ctrlEntry.predTaken
    e.predBhtIndex := ctrlEntry.predBhtIndex
    e.predRasPtr   := ctrlEntry.predRasPtr
  }
  val stage0IsLoad     = issValid0 && e0.info.opClass === OpClass.load
  val stage1IsLoad     = issValid1 && e1.info.opClass === OpClass.load
  val stageLoadBlocked = (stage0IsLoad || stage1IsLoad) && io.lsuLoadFull
  val lateSrcBlocked   =
    (issValid0 && !sourcesReady(e0)) || (issValid1 && !sourcesReady(e1))
  // Slow MDU results complete on slot 0's port; pause execute selection for
  // that single cycle so no fast result can collide with it.
  val mduStall    = if (!p.ExtF) mduRespTake else false.B
  val stageHold   = stageLoadBlocked || lateSrcBlocked || mduStall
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

  io.lsuReqValid := s0Load || s0Store || lsuOnSlot1
  io.lsuReqIdx   := Mux(lsuOnSlot1, issIdx1, issIdx0)
  io.lsuReqEntry := Mux(lsuOnSlot1, lsuReq(e1), lsuReq(e0))

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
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
    comp(0).result := io.lsuBypassData
    comp(0).nextPc := e0.pc + e0.len
  }
  when(s1Load && io.lsuBypassHit) {
    comp(1).valid  := true.B
    comp(1).idx    := issIdx1
    comp(1).result := io.lsuBypassData
    comp(1).nextPc := e1.pc + e1.len
  }

  // Synchronous LSU completions (store execute start or misaligned traps)
  // use the issuing slot's result port, avoiding a collision with the
  // asynchronous load-response completion port.
  def applySyncComp(port: Int, idx: UInt): Unit = {
    comp(port).valid  := true.B
    comp(port).idx    := idx
    comp(port).nextPc := io.lsuSync.nextPc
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

  when(s0MduFast) {
    comp(0).valid  := true.B
    comp(0).idx    := issIdx0
    comp(0).result := mdu.io.mulFastResult
    comp(0).nextPc := e0.pc + e0.len
  }

  when(mduRespTake) {
    val reqEntry = rob(mduIdx)
    val mduPort  = if (p.ExtF) 3 else 0
    comp(mduPort).valid  := true.B
    comp(mduPort).idx    := mduIdx
    comp(mduPort).result := mdu.io.resp.bits.result
    comp(mduPort).nextPc := reqEntry.pc + reqEntry.len
  }

  if (p.ExtF) {
    when(fpuRespTake) {
      val reqEntry = rob(fpuIdx)
      comp(2).valid  := true.B
      comp(2).idx    := fpuIdx
      comp(2).result := fpuRespResult
      comp(2).nextPc := reqEntry.pc + reqEntry.len
      comp(2).fflags := fpuRespFflags
    }
  }

  mdu.io.req.valid   := s0MduSlow && mduState === mduIdle
  mdu.io.req.bits.op := e0.info.funct3
  mdu.io.req.bits.a  := e0.src1Val
  mdu.io.req.bits.b  := e0.src2Val
  mdu.io.resp.ready  := mduState === mduRsp

  // Issue selection stage.
  val pipeLsuBusy =
    (issValid0 &&
      (e0.info.opClass === OpClass.load ||
        e0.info.opClass === OpClass.store)) ||
      (issValid1 &&
        (e1.info.opClass === OpClass.load ||
          e1.info.opClass === OpClass.store))
  val pipeMduBusy =
    issValid0 && e0.info.opClass === OpClass.mdu && e0.info.funct3(2)
  val pipeFpBusy = issValid0 && e0.info.opClass === OpClass.fp

  val issueEnable =
    !stageHold && !serialAtHead && !io.trapValid && !branchFlush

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
    val hit0 = comp(0).valid && !comp(0).exc && comp(0).idx === tag
    val hit1 = comp(1).valid && !comp(1).exc && comp(1).idx === tag
    val hit2 = comp(2).valid && !comp(2).exc && comp(2).idx === tag
    val hit3 = comp(3).valid && !comp(3).exc && comp(3).idx === tag
    val hit4 =
      io.lsuComp.valid && !io.lsuComp.exc && io.lsuComp.idx === tag
    hit0 || hit1 || hit2 || hit3 || hit4
  }

  def loadNext(tag: UInt): Bool =
    io.lsuLoadCompleteNext &&
      ((s0Load && issIdx0 === tag) || (s1Load && issIdx1 === tag))

  // Compute lane conditions in physical ROB order, then rotate only the
  // 1-bit masks into age order. This avoids 16 large head-indexed ROB reads.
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

  for (j <- 0 until RobConfig.Depth) {
    val e           = rob(j)
    val cls         = e.info.opClass
    val isLoad      = cls === OpClass.load
    val isStore     = cls === OpClass.store
    val isMdu       = cls === OpClass.mdu
    val isFp        = cls === OpClass.fp
    val isFastCls   = isFast(cls)
    val inIssuePipe = (issValid0 && issIdx0 === j.U) ||
      (issValid1 && issIdx1 === j.U)
    activeNoPipeP(j) := e.valid && !e.done && !inIssuePipe
    serialCondP(j)   := e.valid &&
      (e.exc || cls === OpClass.csr ||
        cls === OpClass.system)

    val intSrcBypass =
      (!e.info.useRs1 || e.src1Ready || completing(e.src1Tag) ||
        loadNext(e.src1Tag)) &&
        (!e.info.useRs2 || e.src2Ready || completing(e.src2Tag) ||
          loadNext(e.src2Tag))
    val srcReadyBypass =
      if (p.ExtF) {
        intSrcBypass &&
        (!e.info.useFpRs1 || e.fpSrc1Ready || completing(e.fpSrc1Tag) ||
          loadNext(e.fpSrc1Tag)) &&
        (!e.info.useFpRs2 || e.fpSrc2Ready || completing(e.fpSrc2Tag) ||
          loadNext(e.fpSrc2Tag)) &&
        (!e.info.useFpRs3 || e.fpSrc3Ready || completing(e.fpSrc3Tag) ||
          loadNext(e.fpSrc3Tag))
      } else {
        intSrcBypass
      }
    laneBaseP(j) := e.valid && !e.done && !e.issued && !inIssuePipe &&
      !e.exc && srcReadyBypass
    laneFastP(j)    := isFastCls
    laneCtrlP(j)    := isCtrlClass(cls)
    laneLoadP(j)    := isLoad
    laneLsuP(j)     := isLoad || isStore
    laneMduFastP(j) := isMdu && !e.info.funct3(2)
    laneMduSlowP(j) := isMdu && e.info.funct3(2)
    laneFpP(j)      := isFp
  }

  def rotRightConst(m: UInt, amt: Int): UInt =
    if (amt == 0) m
    else Cat(m(amt - 1, 0), m(RobConfig.Depth - 1, amt))

  def ageRotate(m: UInt): UInt = {
    var x = m
    for (b <- 0 until log2Ceil(RobConfig.Depth)) {
      val amt = 1 << b
      x = Mux(head(b), rotRightConst(x, amt), x)
    }
    x
  }

  def ageVec(p: Vec[Bool]): Vec[Bool] = {
    val r = ageRotate(p.asUInt)
    val v = Wire(Vec(RobConfig.Depth, Bool()))
    for (i <- 0 until RobConfig.Depth) {
      v(i) := r(i)
    }
    v
  }

  val activeNoPipe = ageVec(activeNoPipeP)
  val serialCond   = ageVec(serialCondP)
  val laneBase     = ageVec(laneBaseP)
  val laneFast     = ageVec(laneFastP)
  val laneCtrl     = ageVec(laneCtrlP)
  val laneLoad     = ageVec(laneLoadP)
  val laneLsu      = ageVec(laneLsuP)
  val laneMduFast  = ageVec(laneMduFastP)
  val laneMduSlow  = ageVec(laneMduSlowP)
  val laneFp       = ageVec(laneFpP)

  val ctrlCond         = Wire(Vec(RobConfig.Depth, Bool()))
  val storePendingCond = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    ctrlCond(i)         := activeNoPipe(i) && laneCtrl(i)
    storePendingCond(i) := activeNoPipe(i) && laneLsu(i) && !laneLoad(i)
  }
  val ctrlPrefix         = prefixBefore(ctrlCond)
  val storePendingPrefix = prefixBefore(storePendingCond)
  val serialPrefix       = prefixBefore(serialCond)

  val elig = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    val base        = laneBase(i)
    val fastAllowed = base && laneFast(i) && !serialPrefix(i)
    val loadAllowed = base && laneLoad(i) && !serialPrefix(i) &&
      !ctrlPrefix(i) && !storePendingPrefix(i) && !io.lsuLoadFull
    val mduFastAllowed = base && laneMduFast(i) && !serialPrefix(i) &&
      !ctrlPrefix(i)
    val mduSlowAllowed = base && laneMduSlow(i) && !serialPrefix(i) &&
      !ctrlPrefix(i) && mduAvailable && !pipeMduBusy
    val fpAllowed =
      if (p.ExtF) {
        base && laneFp(i) && !serialPrefix(i) &&
        !ctrlPrefix(i) && fpuState === fpuIdle && !pipeFpBusy
      } else {
        false.B
      }
    val otherAllowed =
      base && laneLsu(i) && !laneLoad(i) && !serialPrefix(i)
    elig(i) := fastAllowed || loadAllowed || mduFastAllowed ||
      mduSlowAllowed || fpAllowed || otherAllowed
  }

  val anyPending = rob.map(e => e.valid && !e.done).reduce(_ || _)

  val eligMask = elig.asUInt
  val eligFast = Wire(Vec(RobConfig.Depth, Bool()))
  for (i <- 0 until RobConfig.Depth) {
    eligFast(i) := elig(i) && laneFast(i)
  }
  val eligFastMask  = eligFast.asUInt
  val firstElig     = eligMask & (0.U(RobConfig.Depth.W) - eligMask)
  val sel0Valid     = issueEnable && eligMask.orR
  val sel0Off       = PriorityEncoder(eligMask)
  val sel0Idx       = wrapAdd(head, sel0Off, RobConfig.IdxWidth)
  val firstFastMask = firstElig & eligFastMask
  val sel0Fast      = firstFastMask.orR
  val sel0Ctrl      = (firstElig & laneCtrl.asUInt).orR
  val sel0Lsu       = (firstElig & laneLsu.asUInt).orR

  val restFastMask    = eligFastMask & ~firstFastMask
  val restNonCtrlFast = restFastMask & ~laneCtrl.asUInt
  val eligLsuMask     = eligMask & laneLsu.asUInt
  val lsuCandMask     =
    Mux(sel0Lsu || sel0Ctrl, 0.U(RobConfig.Depth.W), eligLsuMask)
  val sel1CandMask = Mux(
    sel0Fast,
    Mux(sel0Ctrl, restNonCtrlFast, restFastMask),
    eligFastMask,
  ) | lsuCandMask
  val sel1Valid = sel0Valid && sel1CandMask.orR
  val sel1Off   = PriorityEncoder(sel1CandMask)
  val sel1Idx   = wrapAdd(head, sel1Off, RobConfig.IdxWidth)
  val sel0Entry = applyComp(rob(sel0Idx))
  val sel1Entry = applyComp(rob(sel1Idx))
  for (e <- Seq(sel0Entry, sel1Entry)) {
    e.targetAddr   := 0.U
    e.predTaken    := false.B
    e.predBhtIndex := 0.U
    e.predRasPtr   := 0.U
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
    issValid0 := false.B
    issValid1 := false.B
  }.elsewhen(!stageHold) {
    issValid0 := sel0Valid
    issIdx0   := sel0Idx
    issEntry0 := sel0Entry
    issValid1 := sel1Valid
    issIdx1   := sel1Idx
    issEntry1 := sel1Entry
  }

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
  io.branchResolved := (fast0Valid && isCtrlClass(e0.info.opClass)) ||
    (fast1Valid && isCtrlClass(e1.info.opClass))
  io.stallDependency := issueEnable && !sel0Valid && !serialAtHead &&
    anyPending && io.lsuMemIdle && mduState === mduIdle
  io.stallMdu := mduState =/= mduIdle
  val baseAny = laneBase.asUInt.orR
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
    mduState := mduIdle
    fpuState := fpuIdle
  }.otherwise {
    when(mduState === mduIdle) {
      when(mduReqFire) {
        mduState := mduRsp
        mduIdx   := issIdx0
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
      }
    }.elsewhen(fpuState === fpuBusy) {
      when(fpuRespTake) {
        fpuState := fpuIdle
      }
    }
  }
}
