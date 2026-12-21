package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameters
import hamshot.core.BranchFlushPayload
import hamshot.core.FrontendCsrView
import hamshot.core.PcRedirect
import hamshot.core.frontend.branch._
import hamshot.core.rob.DispatchEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.Priv
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause
import hamshot.utils.CoreUtils.pcPlus2
import hamshot.utils.CoreUtils.pcPlus4
import hamshot.utils.CoreUtils.usesFpState

class FrontendIO(implicit p: HamshotParameters[_]) extends Bundle {
  val imem = new FetchPort

  val issueSpace      = Input(UInt(2.W))
  val storeSpace      = Input(UInt(3.W))
  val count           = Input(UInt(RobConfig.CountWidth.W))
  val serializeActive = Input(Bool())
  val csr             = Input(new FrontendCsrView)

  val trapRedirect  = Input(Valid(new PcRedirect))
  val branchFlush   = Input(Valid(new BranchFlushPayload))
  val mretRedirect  = Input(Valid(new PcRedirect))
  val fenceRedirect = Input(Valid(new PcRedirect))

  val bpuUpdate  = Input(Valid(new BpuUpdate))
  val bhtUpdate  = Input(Vec(2, Valid(new BpuBhtUpdate)))
  val bpuRecover = Input(Valid(new BpuRecover))

  val disp1       = Output(Bool())
  val disp2       = Output(Bool())
  val firstSerial = Output(Bool())
  val allocEntry0 = Output(new DispatchEntry)
  val allocEntry1 = Output(new DispatchEntry)
  val allocCount  = Output(UInt(2.W))

  val stallFetchEmpty = Output(Bool())
  val stallRobFull    = Output(Bool())
  val l1Flush         = Output(Bool())
  val l1FlushReady    = Input(Bool())
}

class FrontendSlot(implicit p: HamshotParameters[_]) extends Bundle {
  val valid = Bool()
  val fetch = new FetchInst
}

/**
  * Frontend: pipelined fetch, branch prediction, instruction decode and
  * dual-slot dispatch/rename request generation.
  *
  * Two elastic slots feed rename. Credit checks use registered queue occupancy;
  * slot 1 can only dispatch with slot 0 and consumes the remaining credits.
  */
class Frontend(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new FrontendIO)

  // Submodules & Wiring

  val fetchUnit = Module(new FetchUnit)
  val bpu       = Module(new BranchPredictor)
  val decoder0  = Module(new Decoder)
  val decoder1  = Module(new Decoder)

  bpu.io.query               := fetchUnit.io.bpuQuery
  fetchUnit.io.bpuPrediction := bpu.io.prediction
  bpu.io.update              := io.bpuUpdate
  bpu.io.bhtUpdate           := io.bhtUpdate
  bpu.io.fetchUpdate         := fetchUnit.io.bpuFetchUpdate
  bpu.io.recover             := io.bpuRecover
  io.imem <> fetchUnit.io.imem
  fetchUnit.io.l1FlushReady := io.l1FlushReady
  io.l1Flush                := fetchUnit.io.l1Flush

  val fetchIn0 = fetchUnit.io.out(0).bits
  val fetchIn1 = fetchUnit.io.out(1).bits

  // Slot State & Decode

  val dispSlots = RegInit(
    VecInit(Seq.fill(2)(0.U.asTypeOf(new FrontendSlot))),
  )
  val slot0 = dispSlots(0)
  val slot1 = dispSlots(1)
  val f0    = slot0.fetch
  val f1    = slot1.fetch
  decoder0.io.inst := f0.inst
  decoder1.io.inst := f1.inst
  val di0 = decoder0.io.info
  val di1 = decoder1.io.info

  def rawInst(f: FetchInst): UInt =
    Mux(f.len === 4.U, f.inst, Cat(0.U(16.W), f.raw))

  // Decode & Legality

  val out0Valid = slot0.valid
  val out1Valid = slot1.valid
  val fpEnabled = p.ExtF.B && io.csr.mstatusFS =/= 0.U
  def fpDecodeLegal(info: DecodeInfo): Bool =
    if (!p.ExtF) {
      true.B
    } else {
      val rmOk = !info.rmUsed ||
        Mux(info.rm === 7.U, io.csr.frm <= 4.U, info.rm <= 4.U)
      !usesFpState(info) || (fpEnabled && rmOk)
    }
  val fpLegal0      = fpDecodeLegal(di0)
  val fpLegal1      = fpDecodeLegal(di1)
  val firstFetchExc = f0.fault || !f0.legal || !di0.legal || !fpLegal0
  val firstSysTrap  = di0.opClass === OpClass.system &&
    (di0.systemOp === SystemOp.ecall || di0.systemOp === SystemOp.ebreak)
  val firstExc    = out0Valid && (firstFetchExc || firstSysTrap)
  val firstSerial = firstExc || di0.opClass === OpClass.csr ||
    di0.opClass === OpClass.system || di0.opClass === OpClass.atomic
  val secondOk = out1Valid && !f1.fault && f1.legal && di1.legal &&
    fpLegal1 && di1.opClass =/= OpClass.csr &&
    di1.opClass =/= OpClass.system && di1.opClass =/= OpClass.atomic
  val secondEligible = secondOk

  // Dispatch Control

  val redirectValid = io.trapRedirect.valid || io.branchFlush.valid ||
    io.mretRedirect.valid || io.fenceRedirect.valid
  // Serialized system instructions already block dispatch through
  // serializeActive; keep only non-serial redirects here.
  val dispatchBlock = io.branchFlush.valid || io.csr.irqValid ||
    io.trapRedirect.valid
  val robSpace     = RobConfig.Depth.U - io.count
  val dispatchBase =
    out0Valid && !io.serializeActive && !dispatchBlock
  val store0 = di0.opClass === OpClass.store && !firstExc
  val store1 = di1.opClass === OpClass.store
  val disp1  = dispatchBase && robSpace >= 1.U && io.issueSpace >= 1.U &&
    (!store0 || io.storeSpace >= 1.U)
  val disp2 = disp1 && !firstSerial && secondEligible && robSpace >= 2.U &&
    io.issueSpace >= 2.U && (!store1 || io.storeSpace > store0.asUInt)
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  val consume0        = disp1
  val consume1        = disp2
  val slot1Remains    = out1Valid && !consume1
  val stageEmptyAfter =
    !out0Valid || (consume0 && (!out1Valid || consume1))
  // Redirect clears the slots with priority; FetchUnit gates output valid with
  // its own redirect input, so ready need not depend on redirect sources.
  val takeFetch   = stageEmptyAfter
  val shiftFetch  = consume0 && slot1Remains
  val fetchReady0 = takeFetch || shiftFetch
  val fetchReady1 = takeFetch

  // Fetch Redirect & Handshake

  bpu.io.rasUpdate              := fetchUnit.io.bpuRasUpdate
  fetchUnit.io.bpuRasCheckpoint := bpu.io.rasCheckpoint

  fetchUnit.io.out(0).ready := fetchReady0
  fetchUnit.io.out(1).ready := fetchReady1
  val trapPcPlus2 = pcPlus2(io.trapRedirect.bits.pc)
  val trapPcPlus4 = pcPlus4(io.trapRedirect.bits.pc)
  val nonTrapPc   = Mux(
    io.branchFlush.valid,
    io.branchFlush.bits.target,
    Mux(
      io.fenceRedirect.valid,
      io.fenceRedirect.bits.pc,
      io.mretRedirect.bits.pc,
    ),
  )
  val nonTrapPcPlus2 = pcPlus2(nonTrapPc)
  val nonTrapPcPlus4 = pcPlus4(nonTrapPc)
  fetchUnit.io.redirect.valid   := redirectValid
  fetchUnit.io.redirect.bits.pc :=
    Mux(io.trapRedirect.valid, io.trapRedirect.bits.pc, nonTrapPc)
  fetchUnit.io.redirect.bits.pcPlus2 :=
    Mux(io.trapRedirect.valid, trapPcPlus2, nonTrapPcPlus2)
  fetchUnit.io.redirect.bits.pcPlus4 :=
    Mux(io.trapRedirect.valid, trapPcPlus4, nonTrapPcPlus4)

  // Slot Update

  val nextSlot0 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  val nextSlot1 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  when(redirectValid) {
    // Flush all buffered frontend instructions.
  }.elsewhen(out0Valid && !disp1) {
    nextSlot0 := slot0
    nextSlot1 := slot1
  }.elsewhen(out1Valid && !disp2) {
    nextSlot0 := slot1
    when(fetchReady0 && fetchUnit.io.out(0).valid) {
      nextSlot1.valid := true.B
      nextSlot1.fetch := fetchIn0
    }
  }.elsewhen(takeFetch) {
    when(fetchUnit.io.out(0).valid) {
      nextSlot0.valid := true.B
      nextSlot0.fetch := fetchIn0
    }
    when(fetchUnit.io.out(1).valid) {
      nextSlot1.valid := true.B
      nextSlot1.fetch := fetchIn1
    }
  }
  dispSlots(0) := nextSlot0
  dispSlots(1) := nextSlot1

  // Dispatch Entry Formation

  val initialTval = Mux(
    f0.fault,
    f0.pc,
    Mux(
      firstSysTrap,
      Mux(di0.systemOp === SystemOp.ebreak, f0.pc, 0.U),
      rawInst(f0),
    ),
  )
  def dispatch(f: FetchInst, di: DecodeInfo): DispatchEntry = {
    val e = WireDefault(0.U.asTypeOf(new DispatchEntry))
    e.pc         := f.pc
    e.inst       := (if (p.Sim) f.inst else 0.U)
    e.len        := f.len
    e.info       := di
    e.predTaken  := f.predTaken
    e.targetAddr := Mux(
      di.opClass === OpClass.csr || di.opClass === OpClass.system,
      rawInst(f),
      f.predTarget,
    )
    e.predBhtIndex := f.predBhtIndex
    e.predRasPtr   := f.predRasPtr
    e
  }
  val entry0 = dispatch(f0, di0)
  entry0.tval := initialTval
  entry0.exc  := firstExc
  val ecallCause = Mux(
    io.csr.priv === Priv.U,
    TrapCause.EcallFromU.U,
    Mux(io.csr.priv === Priv.S, TrapCause.EcallFromS.U, TrapCause.EcallFromM.U),
  )
  entry0.cause := Mux(
    f0.fault,
    Mux(
      f0.faultPage,
      TrapCause.InstructionPageFault.U,
      TrapCause.InstructionAccessFault.U,
    ),
    Mux(
      firstSysTrap,
      Mux(
        di0.systemOp === SystemOp.ecall,
        ecallCause,
        TrapCause.Breakpoint.U,
      ),
      TrapCause.IllegalInstruction.U,
    ),
  )

  val entry1 = dispatch(f1, di1)

  // Outputs

  io.disp1           := disp1
  io.disp2           := disp2
  io.firstSerial     := firstSerial
  io.allocEntry0     := entry0
  io.allocEntry1     := entry1
  io.allocCount      := allocCount
  io.stallFetchEmpty := !out0Valid && !io.trapRedirect.valid && !redirectValid
  io.stallRobFull    :=
    out0Valid && robSpace === 0.U && !io.trapRedirect.valid && !redirectValid
}
