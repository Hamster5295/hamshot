package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.CsrFile
import hamshot.core.InterruptInputs
import hamshot.core.exu.Exu
import hamshot.core.frontend.BpuBhtUpdate
import hamshot.core.frontend.BpuRecover
import hamshot.core.frontend.Frontend
import hamshot.core.lsu.Lsu
import hamshot.core.rob.CommitEntry
import hamshot.core.rob.Completion
import hamshot.core.rob.Rob
import hamshot.core.rob.RobConfig
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause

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

  val frontend = Module(new Frontend)
  val robUnit  = Module(new Rob)
  val exu      = Module(new Exu)
  val csr      = Module(new CsrFile)
  val lsu      = Module(new Lsu)

  val rat  = robUnit.io.ratView
  val frat = robUnit.io.fratView

  val head   = robUnit.io.head
  val tail   = robUnit.io.tail
  val count  = robUnit.io.count
  val archPc = robUnit.io.archPc

  val serializeActive = robUnit.io.serializeActive

  val compPorts = if (p.ExtF) 5 else 4
  val comp      = Wire(Vec(compPorts, new Completion))
  for (k <- 0 until compPorts) {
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
  comp(0) := exu.io.comp(0)
  comp(1) := exu.io.comp(1)
  if (p.ExtF) {
    comp(2) := exu.io.comp(2)
    comp(4) := exu.io.comp(3)
    when(lsu.io.comp.valid) {
      comp(3) := lsu.io.comp
    }
  } else {
    comp(2) := lsu.io.comp
    comp(3) := exu.io.comp(3)
  }

  val branchFlush       = exu.io.branchFlush
  val branchFlushIdx    = exu.io.branchFlushIdx
  val branchFlushTarget = exu.io.branchFlushTarget

  val trapValid     = WireDefault(false.B)
  val trapInterrupt = WireDefault(false.B)
  val trapCause     = WireDefault(0.U(6.W))
  val trapTval      = WireDefault(0.U(32.W))
  val trapEpc       = WireDefault(0.U(32.W))
  val trapInst      = WireDefault(0.U(32.W))

  val csrPending       = RegInit(false.B)
  val csrPendingIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  val csrPendingResult = RegInit(0.U(32.W))
  val csrPendingNextPc = RegInit(0.U(32.W))
  val csrPendingExc    = RegInit(false.B)
  val csrPendingTval   = RegInit(0.U(32.W))
  val csrPendingWrite  = RegInit(false.B)
  val csrPendingAddr   = RegInit(0.U(12.W))
  val csrPendingData   = RegInit(0.U(32.W))
  val csrReadAddr      = WireDefault(0.U(12.W))
  val mretExec         = WireDefault(false.B)
  val fenceiExec       = WireDefault(false.B)

  val headEntry = robUnit.io.headEntry

  def sourcesReady(e: CommitEntry): Bool = (!e.info.useRs1 || e.src1Ready) &&
    (!e.info.useRs2 || e.src2Ready) &&
    (!e.info.useFpRs1 || e.fpSrc1Ready) &&
    (!e.info.useFpRs2 || e.fpSrc2Ready) &&
    (!e.info.useFpRs3 || e.fpSrc3Ready)

  def usesFpState(info: DecodeInfo): Bool =
    info.opClass === OpClass.fp || info.writeFpRd ||
      info.useFpRs1 || info.useFpRs2 || info.useFpRs3

  val asyncResp = exu.io.asyncResp

  val serialAtHead = headEntry.valid && !headEntry.done &&
    !headEntry.exc &&
    (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system)

  csrReadAddr := Mux(
    serialAtHead && headEntry.info.opClass === OpClass.csr,
    headEntry.initTarget(31, 20),
    0.U,
  )
  csr.io.readAddr := csrReadAddr

  val csrOld     = csr.io.readData
  val headCsrRs1 = headEntry.initTarget(19, 15)
  val csrSrc     = Mux(
    headEntry.info.funct3(2),
    Cat(0.U(27.W), headCsrRs1),
    robUnit.io.headSrc1Val,
  )
  val csrOp      = headEntry.info.funct3(1, 0)
  val csrDoWrite = (csrOp === 1.U) || (headCsrRs1 =/= 0.U)
  val csrNew     = MuxLookup(csrOp, csrOld)(
    Seq(
      1.U -> csrSrc,
      2.U -> (csrOld | csrSrc),
      3.U -> (csrOld & ~csrSrc),
    ),
  )
  val csrLegal = csr.io.readValid && (!csrDoWrite || csr.io.readWrite)

  val csrExecNow =
    serialAtHead && !csrPending && headEntry.info.opClass === OpClass.csr &&
      sourcesReady(headEntry) && !asyncResp
  val sysExecNow =
    serialAtHead && headEntry.info.opClass === OpClass.system && !asyncResp
  val mretNow   = sysExecNow && headEntry.info.systemOp === SystemOp.mret
  val sysNopNow = sysExecNow && !mretNow

  val csrDeliver = csrPending && !trapValid
  when(csrDeliver) {
    comp(0).valid  := true.B
    comp(0).idx    := csrPendingIdx
    comp(0).result := csrPendingResult
    comp(0).nextPc := csrPendingNextPc
    when(csrPendingExc) {
      comp(0).result := csrPendingTval
      comp(0).exc    := true.B
      comp(0).cause  := TrapCause.IllegalInstruction.U
      comp(0).tval   := csrPendingTval
    }
  }

  when(trapValid) {
    csrPending := false.B
  }.elsewhen(csrDeliver) {
    csrPending := false.B
  }.elsewhen(csrExecNow) {
    csrPending       := true.B
    csrPendingIdx    := head
    csrPendingResult := csrOld
    csrPendingNextPc := headEntry.pc + headEntry.len
    csrPendingExc    := !csrLegal
    csrPendingTval   := headEntry.initTarget
    csrPendingWrite  := csrLegal && csrDoWrite
    csrPendingAddr   := headEntry.initTarget(31, 20)
    csrPendingData   := csrNew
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

  csr.io.write.valid         := csrDeliver && csrPendingWrite && !trapValid
  csr.io.write.bits.addr     := csrPendingAddr
  csr.io.write.bits.data     := csrPendingData
  csr.io.mret                := mretExec && !trapValid
  csr.io.interrupts.software := io.interrupts.software
  csr.io.interrupts.timer    := io.interrupts.timer
  csr.io.interrupts.external := io.interrupts.external

  // --- commit and trap combinational logic ---
  val headValid = headEntry.valid
  val headExc   = headValid && headEntry.exc

  val storeFaultTrap = lsu.io.storeFault && !headExc
  val irqTake        =
    csr.io.irq.valid && count === 0.U && !headExc

  when(headExc) {
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := headEntry.cause
    trapTval      := headEntry.result
    trapEpc       := headEntry.pc
    trapInst      := headEntry.inst
  }.elsewhen(storeFaultTrap) {
    val st = robUnit.io.storeEntry
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := TrapCause.StoreAccessFault.U
    trapTval      := Cat(
      st.compTarget(31, 2),
      Mux(
        st.stStrb(0),
        0.U(2.W),
        Mux(st.stStrb(1), 1.U(2.W), Mux(st.stStrb(2), 2.U(2.W), 3.U(2.W))),
      ),
    )
    trapEpc  := st.pc
    trapInst := st.inst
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

  val canCommit0  = robUnit.io.canCommit0
  val canCommit1  = robUnit.io.canCommit1
  val commitCount = robUnit.io.commitCount
  val eHead1      = robUnit.io.head1Entry

  val storeRetire = lsu.io.storeRetire

  csr.io.instRetire := commitCount

  val fpCommit0     = canCommit0 && usesFpState(headEntry.info)
  val fpCommit1     = canCommit1 && usesFpState(eHead1.info)
  val fpStoreCommit = storeRetire && usesFpState(robUnit.io.storeEntry.info)
  csr.io.fpDirty := fpCommit0 || fpCommit1 || fpStoreCommit
  val fpFlagsValid0 = canCommit0 && headEntry.info.opClass === OpClass.fp
  val fpFlagsValid1 = canCommit1 && eHead1.info.opClass === OpClass.fp
  csr.io.fpFlags.valid := fpFlagsValid0 || fpFlagsValid1
  csr.io.fpFlags.bits  :=
    Mux(fpFlagsValid0, headEntry.fflags, 0.U(5.W)) |
      Mux(fpFlagsValid1, eHead1.fflags, 0.U(5.W))

  // Sim trace output.
  val trace = WireDefault(0.U.asTypeOf(new CommitTrace))
  when(trapValid) {
    trace.valid     := true.B
    trace.pc        := trapEpc
    trace.inst      := trapInst
    trace.trap      := true.B
    trace.interrupt := trapInterrupt
  }.otherwise {
    when(canCommit0) {
      trace.valid := true.B
      trace.pc    := headEntry.pc
      trace.inst  := headEntry.inst
      when(headEntry.info.opClass === OpClass.store) {
        trace.store     := true.B
        trace.storeAddr := headEntry.compTarget
        trace.storeData := headEntry.result
        trace.storeStrb := headEntry.stStrb
      }.otherwise {
        trace.regWrite :=
          headEntry.info.writeRd && headEntry.info.rd =/= 0.U
        trace.rd    := headEntry.info.rd
        trace.wdata := headEntry.result
      }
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

  def commitBhtUpdate(
      e:     CommitEntry,
      valid: Bool,
  ): Valid[BpuBhtUpdate] = {
    val out      = WireDefault(0.U.asTypeOf(Valid(new BpuBhtUpdate)))
    val isBranch = e.info.opClass === OpClass.branch
    val isCtrl   = isBranch || e.info.opClass === OpClass.jal ||
      e.info.opClass === OpClass.jalr
    out.valid         := valid && e.valid && isCtrl && !e.exc
    out.bits.isBranch := isBranch
    out.bits.taken    := e.taken
    out.bits.bhtIndex := e.predBhtIndex
    out.bits.pc       := e.pc
    out
  }

  val bhtUpdate = Wire(Vec(2, Valid(new BpuBhtUpdate)))
  bhtUpdate(0) := commitBhtUpdate(headEntry, canCommit0)
  bhtUpdate(1) := commitBhtUpdate(eHead1, canCommit1)

  val branchResolved  = exu.io.branchResolved
  val issueCount      = exu.io.issueCount
  val stallFetchEmpty = frontend.io.stallFetchEmpty
  val stallRobFull    = frontend.io.stallRobFull
  val stallDependency = exu.io.stallDependency
  val stallSerial     = serializeActive || serialAtHead
  val stallMem        = lsu.io.memBusy
  val stallMdu        = exu.io.stallMdu
  if (p.Sim) {
    io.sim.get.trace                  := trace
    io.sim.get.state.pc               := archPc
    io.sim.get.state.regs             := robUnit.io.intRegs
    io.sim.get.state.fregs            := robUnit.io.fpRegs
    io.sim.get.state.csrs             := csr.io.state
    io.sim.get.stats.branch           := branchResolved
    io.sim.get.stats.branchMiss       := branchFlush
    io.sim.get.stats.redirect         := branchFlush
    io.sim.get.stats.issue            := issueCount
    io.sim.get.stats.dispatch         := frontend.io.allocCount
    io.sim.get.stats.stallFetchEmpty  := stallFetchEmpty
    io.sim.get.stats.stallRobFull     := stallRobFull
    io.sim.get.stats.stallDependency  := stallDependency
    io.sim.get.stats.stallSerial      := stallSerial
    io.sim.get.stats.stallMem         := stallMem
    io.sim.get.stats.stallMdu         := stallMdu
    io.sim.get.stats.issue0           := exu.io.issue0
    io.sim.get.stats.issue1           := exu.io.issue1
    io.sim.get.stats.stallStageLoad   := exu.io.stallStageLoad
    io.sim.get.stats.stallStageAsync  := exu.io.stallStageAsync
    io.sim.get.stats.stallStageStore  := exu.io.stallStageStore
    io.sim.get.stats.branchMissBranch :=
      branchFlush && exu.io.branchFlushKind === 0.U
    io.sim.get.stats.branchMissJal :=
      branchFlush && exu.io.branchFlushKind === 1.U
    io.sim.get.stats.branchMissJalr :=
      branchFlush && exu.io.branchFlushKind === 2.U
    io.sim.get.stats.stallStruct   := exu.io.stallStruct
    io.sim.get.stats.stallSrcEmpty := exu.io.stallSrcEmpty
  }

  // --- FRONTEND module wiring ---
  io.imem <> frontend.io.imem
  frontend.io.ratView           := rat
  frontend.io.fratView          := frat
  frontend.io.robDone           := robUnit.io.doneView
  frontend.io.head              := head
  frontend.io.tail              := tail
  frontend.io.count             := count
  frontend.io.serializeActive   := serializeActive
  frontend.io.headNextPc        := headEntry.pc + headEntry.len
  frontend.io.csrMstatusFS      := csr.io.state.mstatus(14, 13)
  frontend.io.csrFrm            := csr.io.frm
  frontend.io.irqValid          := csr.io.irq.valid
  frontend.io.trapValid         := trapValid
  frontend.io.trapPc            := csr.io.trapPc
  frontend.io.branchFlush       := branchFlush
  frontend.io.branchFlushTarget := branchFlushTarget
  frontend.io.mretExec          := mretExec
  frontend.io.mretPc            := csr.io.mretPc
  frontend.io.fenceiExec        := fenceiExec
  frontend.io.lsuMemIdle        := lsu.io.memIdle
  frontend.io.mduIdle           := exu.io.mduIdle
  frontend.io.bpuUpdate         := exu.io.bpuUpdate
  frontend.io.bhtUpdate         := bhtUpdate
  val bpuRecover = WireDefault(0.U.asTypeOf(Valid(new BpuRecover)))
  bpuRecover.valid         := branchFlush && !trapValid
  bpuRecover.bits.pc       := exu.io.branchFlushPc
  bpuRecover.bits.bhtIndex := exu.io.branchFlushBhtIndex
  bpuRecover.bits.taken    := exu.io.branchFlushTaken
  bpuRecover.bits.isBranch := exu.io.branchFlushKind === 0.U
  bpuRecover.bits.rasPtr   := exu.io.branchFlushRasPtr
  frontend.io.bpuRecover   := bpuRecover
  // --- EXU module wiring ---
  exu.io.issueEntries          := robUnit.io.issueView
  exu.io.serialAtHead          := robUnit.io.serialAtHead
  exu.io.head                  := head
  exu.io.headGeMask            := robUnit.io.headGeMask
  exu.io.pendingCtrlMask       := robUnit.io.pendingCtrlMask
  exu.io.pendingStoreMask      := robUnit.io.pendingStoreMask
  exu.io.pendingSerialMask     := robUnit.io.pendingSerialMask
  exu.io.execMeta              := robUnit.io.execMeta
  exu.io.branchMeta            := robUnit.io.branchMeta
  exu.io.intReadData           := robUnit.io.intReadData
  exu.io.fpReadData            := robUnit.io.fpReadData
  exu.io.valReadData           := robUnit.io.valReadData
  exu.io.csrFrm                := csr.io.frm
  exu.io.trapValid             := trapValid
  exu.io.lsuMemIdle            := lsu.io.memIdle
  exu.io.lsuLoadRespTake       := lsu.io.loadRespTake
  exu.io.lsuLoadCompleteNext   := lsu.io.loadCompleteNext
  exu.io.lsuLoadWakeBpValid    := lsu.io.loadWakeBpValid
  exu.io.lsuLoadWakeBpIdx      := lsu.io.loadWakeBpIdx
  exu.io.lsuLoadWakeMemValid   := lsu.io.loadWakeMemValid
  exu.io.lsuLoadWakeMemIdx     := lsu.io.loadWakeMemIdx
  exu.io.lsuLoadDoneValid      := lsu.io.loadDoneValid
  exu.io.lsuLoadDoneIdx        := lsu.io.loadDoneIdx
  exu.io.lsuLoadDoneResult     := lsu.io.loadDoneResult
  exu.io.lsuStoreRespHandshake := lsu.io.storeRespHandshake
  exu.io.lsuLoadFull           := lsu.io.loadFull
  exu.io.lsuComp               := lsu.io.comp
  exu.io.lsuSync               := lsu.io.sync
  // --- ROB module wiring ---
  robUnit.io.disp1          := frontend.io.disp1
  robUnit.io.disp2          := frontend.io.disp2
  robUnit.io.firstSerial    := frontend.io.firstSerial
  robUnit.io.allocEntry0    := frontend.io.allocEntry0
  robUnit.io.allocEntry1    := frontend.io.allocEntry1
  robUnit.io.intReadAddr    := exu.io.intReadAddr
  robUnit.io.intReadHold    := exu.io.intReadHold
  robUnit.io.fpReadAddr     := exu.io.fpReadAddr
  robUnit.io.valReadAddr    := exu.io.valReadAddr
  robUnit.io.metaReadIdx    := exu.io.metaReadIdx
  robUnit.io.claimMask      := exu.io.claimMask
  robUnit.io.comp           := comp
  robUnit.io.startValid     := lsu.io.startValid
  robUnit.io.startIdx       := lsu.io.startIdx
  robUnit.io.startValidExu  := exu.io.startValid
  robUnit.io.startIdxExu    := exu.io.startIdx
  robUnit.io.trapValid      := trapValid
  robUnit.io.trapPc         := csr.io.trapPc
  robUnit.io.branchFlush    := branchFlush
  robUnit.io.branchFlushIdx := branchFlushIdx
  robUnit.io.storeRetire    := storeRetire
  robUnit.io.storeRetireIdx := lsu.io.storeIdx
  robUnit.io.mretPc         := csr.io.mretPc

  // --- LSU module wiring ---
  io.dmem <> lsu.io.dmem
  lsu.io.storeView   := robUnit.io.storeView
  lsu.io.headStore   := robUnit.io.headStore
  lsu.io.head        := head
  lsu.io.reqValid    := exu.io.lsuReqValid
  lsu.io.reqIdx      := exu.io.lsuReqIdx
  lsu.io.reqEntry    := exu.io.lsuReqEntry
  lsu.io.trapValid   := trapValid
  lsu.io.branchFlush := branchFlush

}
