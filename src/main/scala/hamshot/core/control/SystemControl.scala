package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.cache.CacheMaintenanceReq
import hamshot.core.CsrAddr
import hamshot.core.CsrFile
import hamshot.core.CsrState
import hamshot.core.InterruptInputs
import hamshot.core.rob.Completion
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass
import hamshot.isa.Priv
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause

class SystemControlIO(implicit p: HamshotParameter) extends Bundle {
  val hartId     = Input(UInt(32.W))
  val interrupts = Input(new InterruptInputs)

  val headEntry      = Input(new RetireEntry)
  val head           = Input(UInt(RobConfig.IdxWidth.W))
  val headPd         = Input(UInt(p.PhysWidth.W))
  val csrSource      = Input(UInt(32.W))
  val robDraining    = Input(Bool())
  val asyncResp      = Input(Bool())
  val atomicReadSel2 = Input(Bool())

  val trap           = Input(new TrapReport)
  val fpDirty        = Input(Bool())
  val fpFlags        = Input(Valid(UInt(5.W)))
  val instRetire     = Input(UInt(2.W))
  val cacheMaintDone = Input(Bool())
  val cacheMaint     = Decoupled(new CacheMaintenanceReq)

  val csrState  = Output(new CsrState)
  val frm       = Output(UInt(3.W))
  val mstatusFs = Output(UInt(2.W))
  val priv      = Output(UInt(2.W))
  val satp      = Output(UInt(32.W))
  val mstatus   = Output(UInt(32.W))
  val trapPc    = Output(UInt(32.W))
  val irq       = Output(Valid(UInt(6.W)))

  val serialAtHead   = Output(Bool())
  val serialReadSel2 = Output(Bool())

  val sfenceComplete = Output(Bool())
  val sfenceVa       = Output(UInt(32.W))
  val sfenceAsid     = Output(UInt(9.W))
  val walkAbort      = Output(Bool())

  val mretExec           = Output(Bool())
  val mretPc             = Output(UInt(32.W))
  val pipelineFlushNow   = Output(Bool())
  val pipelineFlushPcNow = Output(UInt(32.W))

  val csrComp      = Output(new Completion)
  val sysExcComp   = Output(new Completion)
  val serialExec0  = Output(new SerialExec0)
  val csrDeliver   = Output(Bool())
  val csrPendingPd = Output(UInt(p.PhysWidth.W))
}

/** CSR file, serialized SYSTEM/CSR execution and cache-maintenance control. */
class SystemControl(implicit p: HamshotParameter) extends Module {
  val io = IO(new SystemControlIO)

  private val csr = Module(new CsrFile)

  private val head      = io.headEntry
  private val headEntry = io.headEntry

  private val serialAtHead = head.valid && !head.done && !head.exc &&
    (head.info.opClass === OpClass.csr ||
      head.info.opClass === OpClass.system ||
      head.info.opClass === OpClass.atomic)
  io.serialAtHead := serialAtHead

  // CSR instruction decode and pending delivery.
  private val csrPending       = RegInit(false.B)
  private val csrPendingIdx    = RegInit(0.U(RobConfig.IdxWidth.W))
  private val csrPendingResult = RegInit(0.U(32.W))
  private val csrPendingPd     = RegInit(0.U(p.PhysWidth.W))
  private val csrPendingNextPc = RegInit(0.U(32.W))
  private val csrPendingExc    = RegInit(false.B)
  private val csrPendingTval   = RegInit(0.U(32.W))
  private val csrPendingWrite  = RegInit(false.B)
  private val csrPendingAddr   = RegInit(0.U(12.W))
  private val csrPendingData   = RegInit(0.U(32.W))
  private val csrSatpMaintDone = RegInit(false.B)
  private val sfencePhase      = RegInit(false.B)
  private val sfenceVaReg      = RegInit(0.U(32.W))

  private val csrReadAddr = Mux(
    serialAtHead && head.info.opClass === OpClass.csr,
    head.targetAddr(31, 20),
    0.U,
  )
  csr.io.readAddr := csrReadAddr

  private val csrOld     = csr.io.readData
  private val headCsrRs1 = head.targetAddr(19, 15)
  private val csrSrc     = Mux(
    head.info.funct3(2),
    Cat(0.U(27.W), headCsrRs1),
    io.csrSource,
  )
  private val csrOp      = head.info.funct3(1, 0)
  private val csrDoWrite = (csrOp === 1.U) || (headCsrRs1 =/= 0.U)
  private val csrNew     = MuxLookup(csrOp, csrOld)(
    Seq(
      1.U -> csrSrc,
      2.U -> (csrOld | csrSrc),
      3.U -> (csrOld & ~csrSrc),
    ),
  )
  private val csrLegal = csr.io.readValid && (!csrDoWrite || csr.io.readWrite)

  private val priv       = csr.io.state.priv
  private val mstatus    = csr.io.state.mstatus
  private val privU      = priv === Priv.U
  private val privS      = priv === Priv.S
  private val privM      = priv === Priv.M
  private val mstatusTvm = mstatus(20)
  private val mstatusTw  = mstatus(21)
  private val mstatusTsr = mstatus(22)

  private val cacheEnabled = p.L1Cache.I.Enabled || p.L1Cache.D.Enabled

  private val csrBaseExecNow =
    serialAtHead && !csrPending && head.info.opClass === OpClass.csr &&
      !io.asyncResp && !io.robDraining
  private val csrSatpWrite = csrBaseExecNow && csrLegal && csrDoWrite &&
    head.targetAddr(31, 20) === CsrAddr.Satp
  private val csrNeedsMaint = cacheEnabled.B && csrSatpWrite
  private val csrExecNow    =
    csrBaseExecNow && (!csrNeedsMaint || csrSatpMaintDone)

  private val sysExecNow = serialAtHead &&
    head.info.opClass === OpClass.system && !io.asyncResp
  private val sysOp          = head.info.systemOp
  private val sysPrivIllegal =
    (sysOp === SystemOp.mret && !privM) ||
      (sysOp === SystemOp.sret && (privU || (privS && mstatusTsr))) ||
      (sysOp === SystemOp.wfi && (privU || (privS && mstatusTw))) ||
      (sysOp === SystemOp.sfenceVma && (privU || (privS && mstatusTvm)))
  private val sysIllegalNow = sysExecNow && sysPrivIllegal
  private val mretNow       = sysExecNow && sysOp === SystemOp.mret && privM
  private val sretNow       = sysExecNow && sysOp === SystemOp.sret &&
    !privU && !(privS && mstatusTsr)
  private val xretNow     = mretNow || sretNow
  private val fenceNow    = sysExecNow && sysOp === SystemOp.fence
  private val fenceiNow   = sysExecNow && sysOp === SystemOp.fencei
  private val sfenceOpNow = sysExecNow && sysOp === SystemOp.sfenceVma &&
    !sysPrivIllegal
  private val sfenceWaiting = sfenceOpNow && !sfencePhase
  private val sfenceVmaNow  = sfenceOpNow && sfencePhase
  // Coherent write-through caches already order stores at the shared bus, so
  // only fence.i needs cache maintenance there.
  private val dFlushNeeded  = (!p.L1Cache.D.WriteThrough).B
  private val sysNeedsMaint = fenceNow || fenceiNow || sfenceVmaNow
  private val sysNopNow     = WireDefault(false.B)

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

  when(io.trap.valid || sysIllegalNow) {
    sfencePhase := false.B
  }.otherwise {
    when(sfenceWaiting) {
      sfenceVaReg := io.csrSource
      sfencePhase := true.B
    }.elsewhen(sfenceVmaNow && sysNopNow) {
      sfencePhase := false.B
    }
  }

  private val csrDeliver        = csrPending && !io.robDraining
  private val satpWriteComplete = csrDeliver && csrPendingWrite &&
    csrPendingAddr === CsrAddr.Satp
  private val csrComp = WireDefault(0.U.asTypeOf(new Completion))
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

  when(io.trap.valid) {
    csrPending := false.B
  }.elsewhen(csrDeliver) {
    csrPending := false.B
  }.elsewhen(csrExecNow) {
    csrPending       := true.B
    csrPendingIdx    := io.head
    csrPendingResult := csrOld
    csrPendingPd     := io.headPd
    csrPendingNextPc := head.pc + head.len
    csrPendingExc    := !csrLegal
    csrPendingTval   := head.targetAddr
    csrPendingWrite  := csrLegal && csrDoWrite
    csrPendingAddr   := head.targetAddr(31, 20)
    csrPendingData   := csrNew
  }
  when(csrExecNow || io.trap.valid) {
    csrSatpMaintDone := false.B
  }

  private val sysExcComp = WireDefault(0.U.asTypeOf(new Completion))
  when(sysIllegalNow) {
    sysExcComp.valid  := true.B
    sysExcComp.idx    := io.head
    sysExcComp.pd     := 0.U
    sysExcComp.exc    := true.B
    sysExcComp.cause  := TrapCause.IllegalInstruction.U
    sysExcComp.tval   := head.targetAddr
    sysExcComp.nextPc := head.pc + head.len
  }

  private val serialExec0 = WireDefault(0.U.asTypeOf(new SerialExec0))
  serialExec0.valid  := xretNow || sysNopNow
  serialExec0.taken  := xretNow
  serialExec0.idx    := io.head
  serialExec0.nextPc := Mux(
    xretNow,
    Mux(mretNow, csr.io.mretPc, csr.io.sretPc),
    head.pc + head.len,
  )

  csr.io.write.valid     := csrDeliver && csrPendingWrite && !io.trap.valid
  csr.io.write.bits.addr := csrPendingAddr
  csr.io.write.bits.data := csrPendingData

  private val sfenceComplete = sysNopNow && sysOp === SystemOp.sfenceVma
  private val sysFlushNow    = sysNopNow &&
    (sysOp === SystemOp.fencei || sysOp === SystemOp.sfenceVma)
  private val pipelineFlushNow   = sysFlushNow || satpWriteComplete
  private val pipelineFlushPcNow = Mux(
    satpWriteComplete,
    csrPendingNextPc,
    head.pc + head.len,
  )

  csr.io.mret                          := mretNow && !io.trap.valid
  csr.io.sret                          := sretNow && !io.trap.valid
  csr.io.hartId                        := io.hartId
  csr.io.interrupts.software           := io.interrupts.software
  csr.io.interrupts.timer              := io.interrupts.timer
  csr.io.interrupts.external           := io.interrupts.external
  csr.io.interrupts.supervisorExternal := io.interrupts.supervisorExternal
  csr.io.trap.valid                    := io.trap.valid
  csr.io.trap.bits.interrupt           := io.trap.interrupt
  csr.io.trap.bits.cause               := io.trap.cause
  csr.io.trap.bits.tval                := io.trap.tval
  csr.io.trap.bits.pc                  := io.trap.epc
  csr.io.instRetire                    := io.instRetire
  csr.io.fpDirty                       := io.fpDirty
  csr.io.fpFlags                       := io.fpFlags

  io.csrState           := csr.io.state
  io.frm                := csr.io.frm
  io.mstatusFs          := csr.io.state.mstatus(14, 13)
  io.priv               := csr.io.state.priv
  io.satp               := csr.io.state.satp
  io.mstatus            := csr.io.state.mstatus
  io.trapPc             := csr.io.trapPc
  io.irq                := csr.io.irq
  io.serialReadSel2     := io.atomicReadSel2 || sfencePhase
  io.sfenceComplete     := sfenceComplete
  io.sfenceVa           := sfenceVaReg
  io.sfenceAsid         := io.csrSource(8, 0)
  io.walkAbort          := satpWriteComplete
  io.mretExec           := xretNow
  io.mretPc             := Mux(mretNow, csr.io.mretPc, csr.io.sretPc)
  io.pipelineFlushNow   := pipelineFlushNow
  io.pipelineFlushPcNow := pipelineFlushPcNow
  io.csrComp            := csrComp
  io.sysExcComp         := sysExcComp
  io.serialExec0        := serialExec0
  io.csrDeliver         := csrDeliver
  io.csrPendingPd       := csrPendingPd
}
