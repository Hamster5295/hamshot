package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.CsrFile
import hamshot.core.InterruptInputs
import hamshot.core.exu.Exu
import hamshot.core.frontend.BpuUpdate
import hamshot.core.frontend.BranchPredictor
import hamshot.core.frontend.Decoder
import hamshot.core.frontend.FetchUnit
import hamshot.core.lsu.Lsu
import hamshot.core.rob.Completion
import hamshot.core.rob.RatEntry
import hamshot.core.rob.Rob
import hamshot.core.rob.RobEntry
import hamshot.core.rob.SourceInfo
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause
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
  val robUnit   = Module(new Rob)
  val decoder0  = Module(new Decoder)
  val decoder1  = Module(new Decoder)
  val exu       = Module(new Exu)
  val csr       = Module(new CsrFile)
  val lsu       = Module(new Lsu)

  val rob  = robUnit.io.entries
  val rat  = robUnit.io.ratView
  val frat = robUnit.io.fratView

  val head   = robUnit.io.head
  val tail   = robUnit.io.tail
  val count  = robUnit.io.count
  val archPc = robUnit.io.archPc

  val serializeActive = robUnit.io.serializeActive

  // Branch resolution update bus to the branch predictor; sampled on clock edge.
  bpu.io.query               := fetchUnit.io.bpuQuery
  fetchUnit.io.bpuPrediction := bpu.io.prediction
  bpu.io.update              := exu.io.bpuUpdate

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
  comp(0) := exu.io.comp(0)
  comp(1) := exu.io.comp(1)
  comp(2) := exu.io.comp(2)
  when(lsu.io.comp.valid) {
    comp(0) := lsu.io.comp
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

  val csrWriteValid = WireDefault(false.B)
  val csrWriteData  = WireDefault(0.U(32.W))
  val csrReadAddr   = WireDefault(0.U(12.W))
  val mretExec      = WireDefault(false.B)
  val fenceiExec    = WireDefault(false.B)

  val headEntry = rob(head)
  val headNext  = (head + 1.U)(3, 0)
  val tailNext  = (tail + 1.U)(3, 0)

  def sourcesReady(e: RobEntry): Bool = (!e.info.useRs1 || e.src1Ready) &&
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

  // --- commit and trap combinational logic ---
  val headValid = headEntry.valid
  val headExc   = headValid && headEntry.exc

  val storeFaultTrap = lsu.io.storeFault && !headExc
  val irqTake        =
    csr.io.irq.valid && count === 0.U && !headExc && !branchFlush

  when(headExc) {
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := headEntry.cause
    trapTval      := headEntry.tval
    trapEpc       := headEntry.pc
    trapInst      := headEntry.raw
  }.elsewhen(storeFaultTrap) {
    val st = rob(lsu.io.storeIdx)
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

  val canCommit0  = robUnit.io.canCommit0
  val canCommit1  = robUnit.io.canCommit1
  val commitCount = robUnit.io.commitCount
  val eHead1      = rob(headNext)

  val storeRetire = lsu.io.storeRetire

  csr.io.instRetire := commitCount

  val fpCommit0     = canCommit0 && usesFpState(headEntry.info)
  val fpCommit1     = canCommit1 && usesFpState(eHead1.info)
  val fpStoreCommit = storeRetire && usesFpState(rob(lsu.io.storeIdx).info)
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

  robUnit.io.intReadAddr(0) := di0.rs1
  robUnit.io.intReadAddr(1) := di0.rs2
  robUnit.io.intReadAddr(2) := di1.rs1
  robUnit.io.intReadAddr(3) := di1.rs2

  robUnit.io.fpReadAddr(0) := di0.rs1
  robUnit.io.fpReadAddr(1) := di0.rs2
  robUnit.io.fpReadAddr(2) := di0.rs3
  robUnit.io.fpReadAddr(3) := di1.rs1
  robUnit.io.fpReadAddr(4) := di1.rs2
  robUnit.io.fpReadAddr(5) := di1.rs3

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

  val src1_0 = resolveSource(di0.useRs1, di0.rs1, robUnit.io.intReadData(0))
  val src2_0 = resolveSource(di0.useRs2, di0.rs2, robUnit.io.intReadData(1))
  val src1_1 = resolveSource(di1.useRs1, di1.rs1, robUnit.io.intReadData(2))
  val src2_1 = resolveSource(di1.useRs2, di1.rs2, robUnit.io.intReadData(3))

  val fpSrc1_0 =
    resolveFpSource(di0.useFpRs1, di0.rs1, robUnit.io.fpReadData(0))
  val fpSrc2_0 =
    resolveFpSource(di0.useFpRs2, di0.rs2, robUnit.io.fpReadData(1))
  val fpSrc3_0 =
    resolveFpSource(di0.useFpRs3, di0.rs3, robUnit.io.fpReadData(2))
  val fpSrc1_1 =
    resolveFpSource(di1.useFpRs1, di1.rs1, robUnit.io.fpReadData(3))
  val fpSrc2_1 =
    resolveFpSource(di1.useFpRs2, di1.rs2, robUnit.io.fpReadData(4))
  val fpSrc3_1 =
    resolveFpSource(di1.useFpRs3, di1.rs3, robUnit.io.fpReadData(5))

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
      ((di1.useRs1 && di1.rs1 === di0.rd) ||
        (di1.useRs2 && di1.rs2 === di0.rd))) ||
      (di0.writeFpRd &&
        ((di1.useFpRs1 && di1.rs1 === di0.rd) ||
          (di1.useFpRs2 && di1.rs2 === di0.rd) ||
          (di1.useFpRs3 && di1.rs3 === di0.rd)))
  val secondEligible = secondOk && !raw01

  val robSpace     = robDepth.U - count
  val dispatchBase =
    out0Valid && !serializeActive && !trapValid && !branchFlush &&
      !csr.io.irq.valid && lsu.io.memIdle && exu.io.mduIdle
  val disp1      = dispatchBase && robSpace >= 1.U
  val disp2      = disp1 && !firstSerial && secondEligible && robSpace >= 2.U
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  fetchUnit.io.out(0).ready   := disp1
  fetchUnit.io.out(1).ready   := disp2
  fetchUnit.io.redirect.valid :=
    trapValid || branchFlush || mretExec || fenceiExec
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

  // Sim trace output.
  val trace = WireDefault(0.U.asTypeOf(new CommitTrace))
  when(trapValid) {
    trace.valid     := true.B
    trace.pc        := trapEpc
    trace.inst      := trapInst
    trace.trap      := true.B
    trace.interrupt := trapInterrupt
  }.elsewhen(storeRetire) {
    val st = rob(lsu.io.storeIdx)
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

  val branchResolved  = exu.io.branchResolved
  val issueCount      = exu.io.issueCount
  val stallFetchEmpty = !out0Valid && !trapValid && !branchFlush
  val stallRobFull    =
    out0Valid && robSpace === 0.U && !trapValid && !branchFlush
  val stallDependency = exu.io.stallDependency
  val stallSerial     = serializeActive || serialAtHead
  val stallMem        = lsu.io.memBusy
  val stallMdu        = exu.io.stallMdu
  if (p.Sim) {
    io.sim.get.trace                 := trace
    io.sim.get.state.pc              := archPc
    io.sim.get.state.regs            := robUnit.io.intRegs
    io.sim.get.state.fregs           := robUnit.io.fpRegs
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

  // --- EXU module wiring ---
  exu.io.robEntries            := rob
  exu.io.head                  := head
  exu.io.csrFrm                := csr.io.frm
  exu.io.trapValid             := trapValid
  exu.io.lsuMemIdle            := lsu.io.memIdle
  exu.io.lsuLoadRespTake       := lsu.io.loadRespTake
  exu.io.lsuStoreRespHandshake := lsu.io.storeRespHandshake
  // --- ROB module wiring ---
  robUnit.io.disp1       := disp1
  robUnit.io.disp2       := disp2
  robUnit.io.firstSerial := firstSerial
  robUnit.io.allocEntry0 := entry0
  robUnit.io.allocEntry1 := entry1
  robUnit.io.comp        := comp
  robUnit.io.startValid  := lsu.io.startValid || exu.io.startValid
  robUnit.io.startIdx    :=
    Mux(lsu.io.startValid, lsu.io.startIdx, exu.io.startIdx)
  robUnit.io.startFwdData   := lsu.io.startFwdData
  robUnit.io.startFwdMask   := lsu.io.startFwdMask
  robUnit.io.trapValid      := trapValid
  robUnit.io.trapPc         := csr.io.trapPc
  robUnit.io.branchFlush    := branchFlush
  robUnit.io.branchFlushIdx := branchFlushIdx
  robUnit.io.storeRetire    := storeRetire
  robUnit.io.storeRetireIdx := lsu.io.storeIdx

  // --- LSU module wiring ---
  io.dmem <> lsu.io.dmem
  lsu.io.robEntries  := rob
  lsu.io.head        := head
  lsu.io.reqValid    := exu.io.lsuReqValid
  lsu.io.reqIsStore  := false.B
  lsu.io.reqIdx      := exu.io.lsuReqIdx
  lsu.io.trapValid   := trapValid
  lsu.io.branchFlush := branchFlush

}
