package hamshot

import chisel3._
import chisel3.util._
import hamshot.cache.CacheMaintenanceReq
import hamshot.cache.CacheStats
import hamshot.core.CsrAddr
import hamshot.core.CsrFile
import hamshot.core.InterruptInputs
import hamshot.core.exu.Exu
import hamshot.core.frontend.BpuBhtUpdate
import hamshot.core.frontend.BpuRecover
import hamshot.core.frontend.Frontend
import hamshot.core.lsu.AtomicReq
import hamshot.core.lsu.AtomicUnit
import hamshot.core.lsu.Lsu
import hamshot.core.lsu.LsuBase
import hamshot.core.lsu.LsuPipelined
import hamshot.core.rob.Completion
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.Rob
import hamshot.core.rob.RobConfig
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.Priv
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause
import hamshot.mmu.Mmu

/** Core top-level interface. All memory and interrupt inputs are sampled in the cycle they are high. */
class HamshotCoreIO(implicit p: HamshotParameter) extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val hartId     = Input(UInt(32.W))
  val ptw        = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None

  // Cache maintenance handshake and observation inputs supplied by the memory subsystem.
  val cacheMaint       = Decoupled(new CacheMaintenanceReq)
  val cacheMaintDone   = Input(Bool())
  val icacheStats      = Input(new CacheStats)
  val dcacheStats      = Input(new CacheStats)
  val ifetchFlush      = Output(Bool())
  val ifetchFlushReady = Input(Bool())
}

/**
  * Dual-issue out-of-order core with a 16-entry reorder buffer and in-order retirement.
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
  val mmu      = Module(new Mmu)
  val lsu: LsuBase = if (p.L1Cache.D.Enabled) {
    Module(new LsuPipelined)
  } else {
    Module(new Lsu)
  }
  val atomic = Module(new AtomicUnit)

  val head   = robUnit.io.head
  val tail   = robUnit.io.tail
  val count  = robUnit.io.count
  val archPc = robUnit.io.archPc

  val serializeActive = robUnit.io.serializeActive

  val comp       = Wire(Vec(4, new Completion))
  val sysExcComp = WireDefault(0.U.asTypeOf(new Completion))
  val csrComp    = WireDefault(0.U.asTypeOf(new Completion))
  val atomicComp = WireDefault(0.U.asTypeOf(new Completion))
  comp(0) := exu.io.comp(0)
  comp(1) := exu.io.comp(1)
  val comp2Sources = VecInit(
    csrComp,
    sysExcComp,
    atomicComp,
    lsu.io.comp,
    exu.io.mulComp.bits,
  )
  val comp2Sel = VecInit(comp2Sources.map(_.valid))
  if (p.Sim) assert(PopCount(comp2Sel) <= 1.U)
  comp(2) := Mux1H(comp2Sel, comp2Sources)
  comp(3) := exu.io.bypassComp
  // Only load and multiply completions can wake a younger instruction in the
  // issue queue; serial CSR/system/atomic completions never share the window
  // with a younger waiter and stay off the wake/issue timing cone.
  val wakeComp2Cand = VecInit(lsu.io.comp, exu.io.mulComp.bits)
  val wakeComp2Ok   = VecInit(wakeComp2Cand.map(c =>
    c.valid && !c.exc && c.pd.orR,
  ))
  val wakeComp2 = WireDefault(0.U.asTypeOf(Valid(UInt(p.PhysWidth.W))))
  wakeComp2.valid := wakeComp2Ok.asUInt.orR
  wakeComp2.bits  := Mux1H(wakeComp2Ok, wakeComp2Cand.map(_.pd))
  val wakeSerialCand = VecInit(csrComp, sysExcComp, atomicComp)
  val wakeSerialOk   = VecInit(wakeSerialCand.map(c =>
    c.valid && !c.exc && c.pd.orR,
  ))
  val wakeSerial = WireDefault(0.U.asTypeOf(Valid(UInt(p.PhysWidth.W))))
  wakeSerial.valid := wakeSerialOk.asUInt.orR
  wakeSerial.bits  := Mux1H(wakeSerialOk, wakeSerialCand.map(_.pd))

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
  val csrPendingPd     = RegInit(0.U(p.PhysWidth.W))
  val csrPendingNextPc = RegInit(0.U(32.W))
  val csrPendingExc    = RegInit(false.B)
  val csrPendingTval   = RegInit(0.U(32.W))
  val csrPendingWrite  = RegInit(false.B)
  val csrPendingAddr   = RegInit(0.U(12.W))
  val csrPendingData   = RegInit(0.U(32.W))
  val csrReadAddr      = WireDefault(0.U(12.W))
  val mretExec         = WireDefault(false.B)
  val csrSatpMaintDone = RegInit(false.B)

  val branchFlushQ         = RegNext(branchFlush, false.B)
  val branchFlushIdxQ      = RegNext(branchFlushIdx)
  val branchFlushTargetQ   = RegNext(branchFlushTarget)
  val branchFlushPcQ       = RegNext(exu.io.branchFlushPc)
  val branchFlushTakenQ    = RegNext(exu.io.branchFlushTaken)
  val branchFlushBhtIndexQ = RegNext(exu.io.branchFlushBhtIndex)
  val branchFlushRasPtrQ   = RegNext(exu.io.branchFlushRasPtr)
  val branchFlushKindQ     = RegNext(exu.io.branchFlushKind)

  val headEntry = robUnit.io.retire(0)
  val eHead1    = robUnit.io.retire(1)

  def usesFpState(info: DecodeInfo): Bool =
    info.opClass === OpClass.fp || info.writeFpRd ||
      info.useFpRs1 || info.useFpRs2 || info.useFpRs3

  val asyncResp = exu.io.asyncResp

  val serialAtHead = headEntry.valid && !headEntry.done &&
    !headEntry.exc &&
    (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system ||
      headEntry.info.opClass === OpClass.atomic)

  val aIdle       = 0.U(2.W)
  val aRead       = 1.U(2.W)
  val aWait       = 2.U(2.W)
  val atomicState = RegInit(aIdle)
  val atomicAddr  = RegInit(0.U(32.W))
  val sfencePhase = RegInit(false.B)
  val sfenceVaReg = RegInit(0.U(32.W))
  val atomicHead  =
    serialAtHead && headEntry.info.opClass === OpClass.atomic
  val atomicReq = WireDefault(0.U.asTypeOf(new AtomicReq))
  atomicReq.op        := headEntry.info.atomicOp
  atomicReq.addr      := atomicAddr
  atomicReq.src2      := robUnit.io.csrSource
  atomic.io.req.valid :=
    atomicState === aRead && atomicHead && !trapValid
  atomic.io.req.bits        := atomicReq
  robUnit.io.serialReadSel2 := (atomicState === aRead) || sfencePhase

  when(trapValid) {
    atomicState := aIdle
  }.otherwise {
    switch(atomicState) {
      is(aIdle) {
        when(atomicHead && lsu.io.idle && !atomic.io.busy) {
          atomicAddr  := robUnit.io.csrSource + headEntry.info.imm
          atomicState := aRead
        }
      }
      is(aRead) {
        when(atomic.io.req.ready) {
          atomicState := aWait
        }
      }
      is(aWait) {
        when(atomic.io.resp.valid) {
          atomicState := aIdle
        }
      }
    }
  }

  atomicComp.valid := atomicState === aWait && atomic.io.resp.valid &&
    !trapValid
  atomicComp.idx    := head
  atomicComp.pd     := robUnit.io.headPd
  atomicComp.result := atomic.io.resp.bits.result
  when(atomic.io.resp.bits.exc) {
    atomicComp.exc   := true.B
    atomicComp.cause := atomic.io.resp.bits.cause
    atomicComp.tval  := atomic.io.resp.bits.tval
  }

  csrReadAddr := Mux(
    serialAtHead && headEntry.info.opClass === OpClass.csr,
    headEntry.targetAddr(31, 20),
    0.U,
  )
  csr.io.readAddr := csrReadAddr

  val csrOld     = csr.io.readData
  val headCsrRs1 = headEntry.targetAddr(19, 15)
  val csrSrc     = Mux(
    headEntry.info.funct3(2),
    Cat(0.U(27.W), headCsrRs1),
    robUnit.io.csrSource,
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

  val priv       = csr.io.state.priv
  val mstatus    = csr.io.state.mstatus
  val privU      = priv === Priv.U
  val privS      = priv === Priv.S
  val privM      = priv === Priv.M
  val mstatusTvm = mstatus(20)
  val mstatusTw  = mstatus(21)
  val mstatusTsr = mstatus(22)

  val cacheEnabled = p.L1Cache.I.Enabled || p.L1Cache.D.Enabled

  val csrBaseExecNow =
    serialAtHead && !csrPending && headEntry.info.opClass === OpClass.csr &&
      !asyncResp && !robUnit.io.draining
  val csrSatpWrite = csrBaseExecNow && csrLegal && csrDoWrite &&
    headEntry.targetAddr(31, 20) === CsrAddr.Satp
  val csrNeedsMaint = cacheEnabled.B && csrSatpWrite
  val csrExecNow    =
    csrBaseExecNow && (!csrNeedsMaint || csrSatpMaintDone)

  val sysExecNow = serialAtHead &&
    headEntry.info.opClass === OpClass.system && !asyncResp
  val sysOp          = headEntry.info.systemOp
  val sysPrivIllegal =
    (sysOp === SystemOp.mret && !privM) ||
      (sysOp === SystemOp.sret && (privU || (privS && mstatusTsr))) ||
      (sysOp === SystemOp.wfi && (privU || (privS && mstatusTw))) ||
      (sysOp === SystemOp.sfenceVma && (privU || (privS && mstatusTvm)))
  val sysIllegalNow = sysExecNow && sysPrivIllegal
  val mretNow       = sysExecNow && sysOp === SystemOp.mret && privM
  val sretNow       = sysExecNow && sysOp === SystemOp.sret &&
    !privU && !(privS && mstatusTsr)
  val xretNow     = mretNow || sretNow
  val fenceNow    = sysExecNow && sysOp === SystemOp.fence
  val fenceiNow   = sysExecNow && sysOp === SystemOp.fencei
  val sfenceOpNow = sysExecNow && sysOp === SystemOp.sfenceVma &&
    !sysPrivIllegal
  val sfenceWaiting = sfenceOpNow && !sfencePhase
  val sfenceVmaNow  = sfenceOpNow && sfencePhase
  // Coherent write-through caches already order stores at the shared bus, so
  // only fence.i needs cache maintenance there.
  val dFlushNeeded  = (!p.L1Cache.D.WriteThrough).B
  val sysNeedsMaint = fenceNow || fenceiNow || sfenceVmaNow
  val sysNopNow     = WireDefault(false.B)

  if (cacheEnabled) {
    val maintBusy       = RegInit(false.B)
    val maintSent       = RegInit(false.B)
    val maintIsFencei   = RegInit(false.B)
    val maintForCsr     = RegInit(false.B)
    val maintDonePulse  = maintBusy && maintSent && io.cacheMaintDone
    val sysMaintDone    = maintDonePulse && !maintForCsr
    val maintTriggerSys = sysExecNow && sysNeedsMaint && !maintBusy
    val maintTriggerCsr =
      csrSatpWrite && !csrSatpMaintDone && !maintBusy

    sysNopNow := sysExecNow && !sysIllegalNow && !xretNow &&
      !sfenceWaiting && (!sysNeedsMaint || sysMaintDone)

    io.cacheMaint.valid            := maintBusy && !maintSent
    io.cacheMaint.bits.flushD      := dFlushNeeded
    io.cacheMaint.bits.waitIdle    := true.B
    io.cacheMaint.bits.invalidateI := maintIsFencei
    when(io.cacheMaint.fire) {
      maintSent := true.B
    }
    when(maintTriggerSys || maintTriggerCsr) {
      maintBusy     := true.B
      maintSent     := false.B
      maintIsFencei := maintTriggerSys && fenceiNow
      maintForCsr   := maintTriggerCsr
    }
    when(maintDonePulse) {
      maintBusy := false.B
      maintSent := false.B
      when(maintForCsr) {
        csrSatpMaintDone := true.B
      }
    }
  } else {
    // With no cache instantiated fence/fence.i keep their original immediate
    // serialized completion and do not pay a maintenance handshake.
    sysNopNow := sysExecNow && !sysIllegalNow && !xretNow && !sfenceWaiting
    io.cacheMaint.valid            := false.B
    io.cacheMaint.bits.flushD      := false.B
    io.cacheMaint.bits.waitIdle    := false.B
    io.cacheMaint.bits.invalidateI := false.B
  }

  when(trapValid || sysIllegalNow) {
    sfencePhase := false.B
  }.otherwise {
    when(sfenceWaiting) {
      sfenceVaReg := robUnit.io.csrSource
      sfencePhase := true.B
    }.elsewhen(sfenceVmaNow && sysNopNow) {
      sfencePhase := false.B
    }
  }

  val csrDeliver        = csrPending && !robUnit.io.draining
  val satpWriteComplete = csrDeliver && csrPendingWrite &&
    csrPendingAddr === CsrAddr.Satp
  when(csrDeliver) {
    csrComp.valid      := true.B
    csrComp.idx        := csrPendingIdx
    csrComp.pd         := csrPendingPd
    csrComp.result     := csrPendingResult
    csrComp.nextPc     := csrPendingNextPc
    csrComp.predTarget := false.B
    when(csrPendingExc) {
      csrComp.exc   := true.B
      csrComp.cause := TrapCause.IllegalInstruction.U
      csrComp.tval  := csrPendingTval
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
    csrPendingPd     := robUnit.io.headPd
    csrPendingNextPc := headEntry.pc + headEntry.len
    csrPendingExc    := !csrLegal
    csrPendingTval   := headEntry.targetAddr
    csrPendingWrite  := csrLegal && csrDoWrite
    csrPendingAddr   := headEntry.targetAddr(31, 20)
    csrPendingData   := csrNew
  }
  when(csrExecNow || trapValid) {
    csrSatpMaintDone := false.B
  }
  when(sysIllegalNow) {
    sysExcComp.valid  := true.B
    sysExcComp.idx    := head
    sysExcComp.pd     := 0.U
    sysExcComp.exc    := true.B
    sysExcComp.cause  := TrapCause.IllegalInstruction.U
    sysExcComp.tval   := headEntry.targetAddr
    sysExcComp.nextPc := headEntry.pc + headEntry.len
  }
  when(xretNow) {
    comp(0).valid      := true.B
    comp(0).taken      := true.B
    comp(0).idx        := head
    comp(0).pd         := 0.U
    comp(0).nextPc     := Mux(mretNow, csr.io.mretPc, csr.io.sretPc)
    comp(0).predTarget := false.B
    mretExec           := true.B
  }
  when(sysNopNow) {
    comp(0).valid      := true.B
    comp(0).idx        := head
    comp(0).pd         := 0.U
    comp(0).nextPc     := headEntry.pc + headEntry.len
    comp(0).predTarget := false.B
  }

  csr.io.write.valid     := csrDeliver && csrPendingWrite && !trapValid
  csr.io.write.bits.addr := csrPendingAddr
  csr.io.write.bits.data := csrPendingData
  val trapFlushQ     = RegInit(false.B)
  val trapPcQ        = RegInit(0.U(32.W))
  val mretFlushQ     = RegInit(false.B)
  val mretPcQ        = RegInit(0.U(32.W))
  val fenceiFlushQ   = RegInit(false.B)
  val fencePcQ       = RegInit(0.U(32.W))
  val sfenceComplete = sysNopNow && sysOp === SystemOp.sfenceVma
  val sysFlushNow    = sysNopNow &&
    (sysOp === SystemOp.fencei || sysOp === SystemOp.sfenceVma)
  val pipelineFlushNow   = sysFlushNow || satpWriteComplete
  val pipelineFlushPcNow =
    Mux(
      satpWriteComplete,
      csrPendingNextPc,
      headEntry.pc + headEntry.len,
    )
  trapFlushQ   := trapValid
  mretFlushQ   := mretExec
  fenceiFlushQ := pipelineFlushNow
  when(trapValid) {
    trapPcQ := csr.io.trapPc
  }
  when(mretExec) {
    mretPcQ := Mux(mretNow, csr.io.mretPc, csr.io.sretPc)
  }
  when(pipelineFlushNow) {
    fencePcQ := pipelineFlushPcNow
  }

  csr.io.mret                          := mretNow && !trapValid
  csr.io.sret                          := sretNow && !trapValid
  csr.io.hartId                        := io.hartId
  csr.io.interrupts.software           := io.interrupts.software
  csr.io.interrupts.timer              := io.interrupts.timer
  csr.io.interrupts.external           := io.interrupts.external
  csr.io.interrupts.supervisorExternal := io.interrupts.supervisorExternal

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
    val st = lsu.io.headStore
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := Mux(
      lsu.io.storeFaultPage,
      TrapCause.StorePageFault.U,
      TrapCause.StoreAccessFault.U,
    )
    trapTval := Cat(
      st.targetAddr(31, 2),
      Mux(
        st.stStrb(0),
        0.U(2.W),
        Mux(st.stStrb(1), 1.U(2.W), Mux(st.stStrb(2), 2.U(2.W), 3.U(2.W))),
      ),
    )
    trapEpc  := headEntry.pc
    trapInst := headEntry.inst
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

  val storeRetire = lsu.io.storeRetire

  csr.io.instRetire := commitCount

  val fpCommit0     = canCommit0 && usesFpState(headEntry.info)
  val fpCommit1     = canCommit1 && usesFpState(eHead1.info)
  val fpStoreCommit = storeRetire && usesFpState(headEntry.info)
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
        trace.storeAddr := lsu.io.headStore.targetAddr
        trace.storeData := lsu.io.headStore.result
        trace.storeStrb := lsu.io.headStore.stStrb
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
      e:     RetireEntry,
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
  val stallDependency = robUnit.io.waiting && !robUnit.io.ready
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
    io.sim.get.stats.stallStruct   := (robUnit.io.ready && !exu.io.issue0)
    io.sim.get.stats.stallSrcEmpty := !robUnit.io.waiting
    io.sim.get.stats.icacheHit     := io.icacheStats.hit
    io.sim.get.stats.icacheMiss    := io.icacheStats.miss
    io.sim.get.stats.dcacheHit     := io.dcacheStats.hit
    io.sim.get.stats.dcacheMiss    := io.dcacheStats.miss
  }

  // --- FRONTEND / MMU module wiring ---
  frontend.io.imem <> mmu.io.imem
  io.imem <> mmu.io.imemPhys
  io.ptw <> mmu.io.ptw
  mmu.io.priv              := csr.io.state.priv
  mmu.io.satp              := csr.io.state.satp
  mmu.io.mstatus           := csr.io.state.mstatus
  mmu.io.sfence            := sfenceComplete
  mmu.io.sfenceVa          := sfenceVaReg
  mmu.io.sfenceAsid        := robUnit.io.csrSource(8, 0)
  mmu.io.walkAbort         := satpWriteComplete
  frontend.io.l1FlushReady := io.ifetchFlushReady
  io.ifetchFlush           := frontend.io.l1Flush
  mmu.io.fetchFlush        := frontend.io.l1Flush && io.ifetchFlushReady &&
    (if (p.L1Cache.I.Enabled) true.B else false.B)
  frontend.io.issueSpace        := robUnit.io.issueSpace
  frontend.io.storeSpace        := lsu.io.storeSpace
  frontend.io.fencePc           := fencePcQ
  frontend.io.count             := count
  frontend.io.serializeActive   := serializeActive
  frontend.io.csrMstatusFS      := csr.io.state.mstatus(14, 13)
  frontend.io.csrFrm            := csr.io.frm
  frontend.io.csrPriv           := csr.io.state.priv
  frontend.io.irqValid          := csr.io.irq.valid
  frontend.io.trapRedirect      := trapFlushQ
  frontend.io.trapPc            := trapPcQ
  frontend.io.branchFlush       := branchFlushQ
  frontend.io.branchFlushTarget := branchFlushTargetQ
  frontend.io.mretExec          := mretFlushQ
  frontend.io.mretPc            := mretPcQ
  frontend.io.fenceiExec        := fenceiFlushQ
  frontend.io.bpuUpdate         := exu.io.bpuUpdate
  frontend.io.bhtUpdate         := bhtUpdate
  val bpuRecover = WireDefault(0.U.asTypeOf(Valid(new BpuRecover)))
  bpuRecover.valid         := branchFlushQ
  bpuRecover.bits.pc       := branchFlushPcQ
  bpuRecover.bits.bhtIndex := branchFlushBhtIndexQ
  bpuRecover.bits.taken    := branchFlushTakenQ
  bpuRecover.bits.isBranch := branchFlushKindQ === 0.U
  bpuRecover.bits.rasPtr   := branchFlushRasPtrQ
  frontend.io.bpuRecover   := bpuRecover
  // --- EXU module wiring ---
  exu.io.issue         := robUnit.io.issue
  exu.io.operands      := robUnit.io.operands
  exu.io.draining      := robUnit.io.draining
  robUnit.io.executing := exu.io.executing
  robUnit.io.active    := exu.io.active
  robUnit.io.hold      := exu.io.hold
  robUnit.io.mulBypass := exu.io.mulBypass
  robUnit.io.mulWake   := exu.io.mulWake
  val directWake = WireDefault(0.U.asTypeOf(Valid(UInt(p.PhysWidth.W))))
  directWake.valid := exu.io.asyncResp || csrDeliver
  directWake.bits  := Mux(
    exu.io.asyncResp,
    exu.io.asyncPd,
    csrPendingPd,
  )
  robUnit.io.directWake        := directWake
  exu.io.csrFrm                := csr.io.frm
  exu.io.trapValid             := trapValid
  exu.io.robHead               := robUnit.io.head
  exu.io.lsuCompBusy           := lsu.io.comp.valid
  exu.io.lsuLateValid          := lsu.io.lateValid
  exu.io.lsuStoreRespHandshake := lsu.io.storeRespHandshake
  exu.io.lsuLoadFull           := lsu.io.loadFull
  exu.io.lsuSync               := lsu.io.sync
  exu.io.lsuBypassHit          := lsu.io.bypassHit
  exu.io.lsuBypassData         := lsu.io.bypassData
  exu.io.lsuBypassEff          := lsu.io.bypassEff
  exu.io.lsuBypassFunc         := lsu.io.bypassFunc
  // --- ROB module wiring ---
  robUnit.io.alloc(0).valid    := frontend.io.disp1
  robUnit.io.alloc(1).valid    := frontend.io.disp2
  robUnit.io.alloc(0).bits     := frontend.io.allocEntry0
  robUnit.io.alloc(1).bits     := frontend.io.allocEntry1
  robUnit.io.firstSerial       := frontend.io.firstSerial
  robUnit.io.comp              := comp
  robUnit.io.wakeComp2         := wakeComp2
  robUnit.io.wakeSerial        := wakeSerial
  robUnit.io.trapValid         := trapValid
  robUnit.io.trapPc            := csr.io.trapPc
  robUnit.io.branchFlush       := branchFlushQ
  robUnit.io.branchFlushIdx    := branchFlushIdxQ
  robUnit.io.branchFlushTarget := branchFlushTargetQ
  robUnit.io.branchFlushTaken  := branchFlushTakenQ
  robUnit.io.storeRetire       := storeRetire

  atomic.io.trapValid   := trapValid
  atomic.io.branchFlush := branchFlush
  atomic.io.storeRetire := storeRetire
  atomic.io.storeAddr   := lsu.io.headStore.targetAddr

  // Dispatch reserves SQ entries in program order, even for out-of-order fills.
  // The serialized head-only atomic engine borrows the ordered data port while
  // active; the ordinary LSU is idle at that point. Both sources feed the MMU
  // virtual data port so atomics go through Sv32 translation and PMA checks.
  val atomicBus = atomic.io.busActive
  mmu.io.dmem.req.valid :=
    Mux(atomicBus, atomic.io.dmem.req.valid, lsu.io.dmem.req.valid)
  mmu.io.dmem.req.bits :=
    Mux(atomicBus, atomic.io.dmem.req.bits, lsu.io.dmem.req.bits)
  mmu.io.dmem.resp.ready :=
    Mux(atomicBus, atomic.io.dmem.resp.ready, lsu.io.dmem.resp.ready)
  lsu.io.dmem.req.ready     := !atomicBus && mmu.io.dmem.req.ready
  atomic.io.dmem.req.ready  := atomicBus && mmu.io.dmem.req.ready
  lsu.io.dmem.resp.valid    := !atomicBus && mmu.io.dmem.resp.valid
  lsu.io.dmem.resp.bits     := mmu.io.dmem.resp.bits
  atomic.io.dmem.resp.valid := atomicBus && mmu.io.dmem.resp.valid
  atomic.io.dmem.resp.bits  := mmu.io.dmem.resp.bits
  io.dmem <> mmu.io.dmemPhys
  for (i <- 0 until 2) {
    val a = robUnit.io.alloc(i)
    lsu.io.allocStore(i) :=
      a.valid && !a.bits.exc && a.bits.info.opClass === OpClass.store
  }
  lsu.io.tail           := tail
  lsu.io.branchFlushIdx := branchFlushIdxQ
  lsu.io.head           := head
  lsu.io.reqValid       := exu.io.lsuReqValid
  lsu.io.reqIdx         := exu.io.lsuReqIdx
  lsu.io.reqEntry       := exu.io.lsuReqEntry
  lsu.io.fastValid      := exu.io.fastReqValid
  lsu.io.fastIdx        := exu.io.fastReqIdx
  lsu.io.fastEntry      := exu.io.fastReqEntry
  lsu.io.trapValid      := trapValid
  lsu.io.branchFlush    := branchFlushQ

}
