package hamshot

import chisel3._
import chisel3.util._
import hamshot.cache.CacheMaintenanceReq
import hamshot.cache.CacheStats
import hamshot.core.CsrAddr
import hamshot.core.CsrFile
import hamshot.core.InterruptInputs
import hamshot.core.control.CommitUnit
import hamshot.core.control.CompletionUnit
import hamshot.core.control.RedirectUnit
import hamshot.core.control.SimMonitor
import hamshot.core.control.SystemControl
import hamshot.core.exu.Exu
import hamshot.core.frontend.BpuBhtUpdate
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
import hamshot.utils.CoreUtils.isCtrlClass
import hamshot.utils.CoreUtils.usesFpState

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
  val mmu      = Module(new Mmu)
  val lsu: LsuBase = if (p.L1Cache.D.Enabled) {
    Module(new LsuPipelined)
  } else {
    Module(new Lsu)
  }
  val atomic     = Module(new AtomicUnit)
  val redirect   = Module(new RedirectUnit)
  val completion = Module(new CompletionUnit)
  val commit     = Module(new CommitUnit)
  val systemCtrl = Module(new SystemControl)

  val head   = robUnit.io.head
  val tail   = robUnit.io.tail
  val count  = robUnit.io.count
  val archPc = robUnit.io.archPc

  val serializeActive = robUnit.io.serializeActive

  val atomicComp = WireDefault(0.U.asTypeOf(new Completion))

  val branchFlush       = exu.io.branchFlush
  val branchFlushIdx    = exu.io.branchFlushIdx
  val branchFlushTarget = exu.io.branchFlushTarget

  val trap          = commit.io.trap
  val trapValid     = trap.valid
  val trapInterrupt = trap.interrupt
  val trapCause     = trap.cause
  val trapTval      = trap.tval
  val trapEpc       = trap.epc
  val trapInst      = trap.inst

  val headEntry = robUnit.io.retire(0)
  val eHead1    = robUnit.io.retire(1)

  val asyncResp = exu.io.asyncResp

  val serialAtHead = systemCtrl.io.serialAtHead

  val sIdle       = 0.U(2.W)
  val sRead       = 1.U(2.W)
  val sWait       = 2.U(2.W)
  val atomicState = RegInit(sIdle)
  val atomicAddr  = RegInit(0.U(32.W))
  val atomicHead  =
    serialAtHead && headEntry.info.opClass === OpClass.atomic
  val atomicReq = WireDefault(0.U.asTypeOf(new AtomicReq))
  atomicReq.op        := headEntry.info.atomicOp
  atomicReq.addr      := atomicAddr
  atomicReq.src2      := robUnit.io.csrSource
  atomic.io.req.valid :=
    atomicState === sRead && atomicHead && !trapValid
  atomic.io.req.bits           := atomicReq
  systemCtrl.io.atomicReadSel2 := atomicState === sRead
  robUnit.io.serialReadSel2    := systemCtrl.io.serialReadSel2

  when(trapValid) {
    atomicState := sIdle
  }.otherwise {
    switch(atomicState) {
      is(sIdle) {
        when(atomicHead && lsu.io.idle && !atomic.io.busy) {
          atomicAddr  := robUnit.io.csrSource + headEntry.info.imm
          atomicState := sRead
        }
      }
      is(sRead) {
        when(atomic.io.req.ready) {
          atomicState := sWait
        }
      }
      is(sWait) {
        when(atomic.io.resp.valid) {
          atomicState := sIdle
        }
      }
    }
  }

  atomicComp.valid := atomicState === sWait && atomic.io.resp.valid &&
    !trapValid
  atomicComp.idx    := head
  atomicComp.pd     := robUnit.io.headPd
  atomicComp.result := atomic.io.resp.bits.result
  when(atomic.io.resp.bits.exc) {
    atomicComp.exc   := true.B
    atomicComp.cause := atomic.io.resp.bits.cause
    atomicComp.tval  := atomic.io.resp.bits.tval
  }

  val storeRetire = lsu.io.storeRetire

  // --- completion and commit wiring ---
  completion.io.exuComp       := exu.io.comp
  completion.io.exuBypassComp := exu.io.bypassComp
  completion.io.exuMulComp    := exu.io.mulComp
  completion.io.lsuComp       := lsu.io.comp
  completion.io.atomicComp    := atomicComp
  completion.io.csrComp       := systemCtrl.io.csrComp
  completion.io.sysExcComp    := systemCtrl.io.sysExcComp
  completion.io.serialExec0   := systemCtrl.io.serialExec0
  completion.io.asyncResp     := exu.io.asyncResp
  completion.io.asyncPd       := exu.io.asyncPd
  completion.io.csrDeliver    := systemCtrl.io.csrDeliver
  completion.io.csrPendingPd  := systemCtrl.io.csrPendingPd

  commit.io.headEntry      := headEntry
  commit.io.eHead1         := eHead1
  commit.io.canCommit0     := robUnit.io.canCommit0
  commit.io.canCommit1     := robUnit.io.canCommit1
  commit.io.commitCount    := robUnit.io.commitCount
  commit.io.archPc         := archPc
  commit.io.robCount       := count
  commit.io.storeFault     := lsu.io.storeFault
  commit.io.storeFaultPage := lsu.io.storeFaultPage
  commit.io.headStore      := lsu.io.headStore
  commit.io.storeRetire    := storeRetire
  commit.io.csrIrq         := systemCtrl.io.irq

  // --- system control wiring ---
  systemCtrl.io.hartId           := io.hartId
  systemCtrl.io.interrupts       := io.interrupts
  systemCtrl.io.headEntry        := headEntry
  systemCtrl.io.head             := head
  systemCtrl.io.headPd           := robUnit.io.headPd
  systemCtrl.io.csrSource        := robUnit.io.csrSource
  systemCtrl.io.robDraining      := robUnit.io.draining
  systemCtrl.io.asyncResp        := exu.io.asyncResp
  systemCtrl.io.trap             := commit.io.trap
  systemCtrl.io.fpDirty          := commit.io.fpDirty
  systemCtrl.io.fpFlags          := commit.io.fpFlags
  systemCtrl.io.instRetire       := commit.io.instRetire
  systemCtrl.io.cacheMaintDone   := io.cacheMaintDone
  io.cacheMaint.valid            := systemCtrl.io.cacheMaint.valid
  io.cacheMaint.bits             := systemCtrl.io.cacheMaint.bits
  systemCtrl.io.cacheMaint.ready := io.cacheMaint.ready

  // --- redirect pipeline wiring ---
  redirect.io.branchFlush         := branchFlush
  redirect.io.branchFlushIdx      := branchFlushIdx
  redirect.io.branchFlushTarget   := branchFlushTarget
  redirect.io.branchFlushPc       := exu.io.branchFlushPc
  redirect.io.branchFlushTaken    := exu.io.branchFlushTaken
  redirect.io.branchFlushBhtIndex := exu.io.branchFlushBhtIndex
  redirect.io.branchFlushRasPtr   := exu.io.branchFlushRasPtr
  redirect.io.branchFlushKind     := exu.io.branchFlushKind
  redirect.io.trapValid           := trapValid
  redirect.io.trapPc              := systemCtrl.io.trapPc
  redirect.io.mretExec            := systemCtrl.io.mretExec
  redirect.io.mretPc              := systemCtrl.io.mretPc
  redirect.io.pipelineFlushNow    := systemCtrl.io.pipelineFlushNow
  redirect.io.pipelineFlushPcNow  := systemCtrl.io.pipelineFlushPcNow

  // --- FRONTEND / MMU module wiring ---
  frontend.io.imem <> mmu.io.imem
  io.imem <> mmu.io.imemPhys
  io.ptw <> mmu.io.ptw
  mmu.io.priv              := systemCtrl.io.priv
  mmu.io.satp              := systemCtrl.io.satp
  mmu.io.mstatus           := systemCtrl.io.mstatus
  mmu.io.sfence            := systemCtrl.io.sfenceComplete
  mmu.io.sfenceVa          := systemCtrl.io.sfenceVa
  mmu.io.sfenceAsid        := systemCtrl.io.sfenceAsid
  mmu.io.walkAbort         := systemCtrl.io.walkAbort
  frontend.io.l1FlushReady := io.ifetchFlushReady
  io.ifetchFlush           := frontend.io.l1Flush
  mmu.io.fetchFlush        := frontend.io.l1Flush && io.ifetchFlushReady &&
    (if (p.L1Cache.I.Enabled) true.B else false.B)
  frontend.io.issueSpace        := robUnit.io.issueSpace
  frontend.io.storeSpace        := lsu.io.storeSpace
  frontend.io.fencePc           := redirect.io.fencePcQ
  frontend.io.count             := count
  frontend.io.serializeActive   := serializeActive
  frontend.io.csrMstatusFS      := systemCtrl.io.mstatusFs
  frontend.io.csrFrm            := systemCtrl.io.frm
  frontend.io.csrPriv           := systemCtrl.io.priv
  frontend.io.irqValid          := systemCtrl.io.irq.valid
  frontend.io.trapRedirect      := redirect.io.trapFlushQ
  frontend.io.trapPc            := redirect.io.trapPcQ
  frontend.io.branchFlush       := redirect.io.branchFlushQ
  frontend.io.branchFlushTarget := redirect.io.branchFlushTargetQ
  frontend.io.mretExec          := redirect.io.mretFlushQ
  frontend.io.mretPc            := redirect.io.mretPcQ
  frontend.io.fenceiExec        := redirect.io.fenceiFlushQ
  frontend.io.bpuUpdate         := exu.io.bpuUpdate
  frontend.io.bhtUpdate         := commit.io.bhtUpdate
  frontend.io.bpuRecover        := redirect.io.bpuRecover
  // --- EXU module wiring ---
  exu.io.issue                 := robUnit.io.issue
  exu.io.operands              := robUnit.io.operands
  exu.io.draining              := robUnit.io.draining
  robUnit.io.executing         := exu.io.executing
  robUnit.io.active            := exu.io.active
  robUnit.io.hold              := exu.io.hold
  robUnit.io.mulBypass         := exu.io.mulBypass
  robUnit.io.mulWake           := exu.io.mulWake
  exu.io.csrFrm                := systemCtrl.io.frm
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
  robUnit.io.comp              := completion.io.comp
  robUnit.io.wakeComp2         := completion.io.wakeComp2
  robUnit.io.wakeSerial        := completion.io.wakeSerial
  robUnit.io.directWake        := completion.io.directWake
  robUnit.io.trapValid         := trapValid
  robUnit.io.trapPc            := systemCtrl.io.trapPc
  robUnit.io.branchFlush       := redirect.io.branchFlushQ
  robUnit.io.branchFlushIdx    := redirect.io.branchFlushIdxQ
  robUnit.io.branchFlushTarget := redirect.io.branchFlushTargetQ
  robUnit.io.branchFlushTaken  := redirect.io.branchFlushTakenQ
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
  lsu.io.branchFlushIdx := redirect.io.branchFlushIdxQ
  lsu.io.head           := head
  lsu.io.reqValid       := exu.io.lsuReqValid
  lsu.io.reqIdx         := exu.io.lsuReqIdx
  lsu.io.reqEntry       := exu.io.lsuReqEntry
  lsu.io.fastValid      := exu.io.fastReqValid
  lsu.io.fastIdx        := exu.io.fastReqIdx
  lsu.io.fastEntry      := exu.io.fastReqEntry
  lsu.io.trapValid      := trapValid
  lsu.io.branchFlush    := redirect.io.branchFlushQ

  if (p.Sim) {
    val simMon = Module(new SimMonitor)
    simMon.io.trapValid       := trapValid
    simMon.io.trapInterrupt   := trapInterrupt
    simMon.io.trapEpc         := trapEpc
    simMon.io.trapInst        := trapInst
    simMon.io.canCommit0      := robUnit.io.canCommit0
    simMon.io.canCommit1      := robUnit.io.canCommit1
    simMon.io.headEntry       := headEntry
    simMon.io.eHead1          := eHead1
    simMon.io.headStore       := lsu.io.headStore
    simMon.io.archPc          := archPc
    simMon.io.intRegs         := robUnit.io.intRegs
    simMon.io.fpRegs          := robUnit.io.fpRegs
    simMon.io.csrs            := systemCtrl.io.csrState
    simMon.io.branchResolved  := exu.io.branchResolved
    simMon.io.branchFlush     := branchFlush
    simMon.io.branchFlushKind := exu.io.branchFlushKind
    simMon.io.issueCount      := exu.io.issueCount
    simMon.io.dispatchCount   := frontend.io.allocCount
    simMon.io.stallFetchEmpty := frontend.io.stallFetchEmpty
    simMon.io.stallRobFull    := frontend.io.stallRobFull
    simMon.io.stallDependency := robUnit.io.waiting && !robUnit.io.ready
    simMon.io.serializeActive := serializeActive
    simMon.io.serialAtHead    := serialAtHead
    simMon.io.stallMem        := lsu.io.memBusy
    simMon.io.stallMdu        := exu.io.stallMdu
    simMon.io.issue0          := exu.io.issue0
    simMon.io.issue1          := exu.io.issue1
    simMon.io.stallStageLoad  := exu.io.stallStageLoad
    simMon.io.stallStageAsync := exu.io.stallStageAsync
    simMon.io.stallStageStore := exu.io.stallStageStore
    simMon.io.robReady        := robUnit.io.ready
    simMon.io.robWaiting      := robUnit.io.waiting
    simMon.io.icacheStats     := io.icacheStats
    simMon.io.dcacheStats     := io.dcacheStats
    io.sim.get                := simMon.io.sim
  }

}
