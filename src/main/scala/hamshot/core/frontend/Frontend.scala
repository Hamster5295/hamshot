package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.core.rob.DispatchEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause

class FrontendIO(implicit p: HamshotParameter) extends Bundle {
  val imem = new FetchPort

  val fencePc         = Input(UInt(32.W))
  val issueSpace      = Input(UInt(2.W))
  val storeSpace      = Input(UInt(3.W))
  val count           = Input(UInt(RobConfig.CountWidth.W))
  val serializeActive = Input(Bool())

  val csrMstatusFS = Input(UInt(2.W))
  val csrFrm       = Input(UInt(3.W))
  val irqValid     = Input(Bool())

  val trapValid         = Input(Bool())
  val trapPc            = Input(UInt(32.W))
  val branchFlush       = Input(Bool())
  val branchFlushTarget = Input(UInt(32.W))
  val branchFlushEarly  = Input(Bool())
  val mretExec          = Input(Bool())
  val mretPc            = Input(UInt(32.W))
  val fenceiExec        = Input(Bool())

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
}

class FrontendSlot(implicit p: HamshotParameter) extends Bundle {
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
class Frontend(implicit p: HamshotParameter) extends Module {
  val io = IO(new FrontendIO)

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

  def usesFpState(info: DecodeInfo): Bool =
    info.opClass === OpClass.fp || info.writeFpRd ||
      info.useFpRs1 || info.useFpRs2 || info.useFpRs3

  val fetchIn0 = fetchUnit.io.out(0).bits
  val fetchIn1 = fetchUnit.io.out(1).bits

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

  val out0Valid = slot0.valid
  val out1Valid = slot1.valid
  val fpEnabled = p.ExtF.B && io.csrMstatusFS =/= 0.U
  def fpDecodeLegal(info: DecodeInfo): Bool =
    if (!p.ExtF) {
      true.B
    } else {
      val rmOk = !info.rmUsed ||
        Mux(info.rm === 7.U, io.csrFrm <= 4.U, info.rm <= 4.U)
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
  val secondEligible = secondOk

  val redirectValid = io.trapValid || io.branchFlush ||
    io.mretExec || io.fenceiExec
  val redirectKill = redirectValid || io.branchFlushEarly
  val robSpace     = RobConfig.Depth.U - io.count
  val dispatchBase =
    out0Valid && !io.serializeActive && !redirectValid && !io.irqValid
  val store0 = di0.opClass === OpClass.store && !firstExc
  val store1 = di1.opClass === OpClass.store
  val disp1  = dispatchBase && robSpace >= 1.U && io.issueSpace >= 1.U &&
    (!store0 || io.storeSpace >= 1.U)
  val disp2 = disp1 && !firstSerial && secondEligible && robSpace >= 2.U &&
    io.issueSpace >= 2.U && (!store1 || io.storeSpace > store0.asUInt)
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  // Fetch-side consumption ignores the early backend flush pulse. The slots
  // are cleared by redirectKill regardless, and keeping branchFlushEarly out
  // of the fetch-unit handshake keeps the execute-to-fetch redirect path short.
  val dispatchBaseFetch =
    out0Valid && !io.serializeActive && !redirectValid && !io.irqValid
  val disp1Fetch = dispatchBaseFetch && robSpace >= 1.U &&
    io.issueSpace >= 1.U && (!store0 || io.storeSpace >= 1.U)
  val disp2Fetch = disp1Fetch && !firstSerial && secondEligible &&
    robSpace >= 2.U && io.issueSpace >= 2.U &&
    (!store1 || io.storeSpace > store0.asUInt)
  val consume0Fetch        = disp1Fetch
  val consume1Fetch        = disp2Fetch
  val slot1RemainsFetch    = out1Valid && !consume1Fetch
  val stageEmptyAfterFetch =
    !out0Valid || (consume0Fetch && (!out1Valid || consume1Fetch))
  val takeFetch   = !redirectValid && stageEmptyAfterFetch
  val shiftFetch  = !redirectValid && consume0Fetch && slot1RemainsFetch
  val fetchReady0 = takeFetch || shiftFetch
  val fetchReady1 = takeFetch

  val earlyRas = WireDefault(0.U.asTypeOf(Vec(2, Valid(new BpuRasUpdate))))
  def rasCall(inst: UInt): Bool =
    (inst(6, 0) === "b1101111".U || inst(6, 0) === "b1100111".U) &&
      inst(11, 7) === 1.U
  def rasReturn(inst: UInt): Bool =
    inst(6, 0) === "b1100111".U &&
      (inst(19, 15) === 1.U || inst(19, 15) === 5.U)
  val rasPop0 = fetchUnit.io.out(0).valid && fetchReady0 &&
    !fetchIn0.fault && fetchIn0.legal
  val rasPop1 = rasPop0 && fetchReady1 && fetchUnit.io.out(1).valid &&
    !fetchIn1.fault && fetchIn1.legal
  earlyRas(0).valid         := rasPop0
  earlyRas(0).bits.isCall   := rasCall(fetchIn0.inst)
  earlyRas(0).bits.isReturn := rasReturn(fetchIn0.inst)
  earlyRas(0).bits.retAddr  := fetchIn0.pc + fetchIn0.len
  earlyRas(1).valid         := rasPop1
  earlyRas(1).bits.isCall   := rasCall(fetchIn1.inst)
  earlyRas(1).bits.isReturn := rasReturn(fetchIn1.inst)
  earlyRas(1).bits.retAddr  := fetchIn1.pc + fetchIn1.len
  bpu.io.rasUpdate          := earlyRas

  fetchUnit.io.out(0).ready     := fetchReady0
  fetchUnit.io.out(1).ready     := fetchReady1
  fetchUnit.io.redirect.valid   := redirectValid
  fetchUnit.io.redirect.bits.pc := Mux(
    io.trapValid,
    io.trapPc,
    Mux(
      io.branchFlush,
      io.branchFlushTarget,
      Mux(io.fenceiExec, io.fencePc, io.mretPc),
    ),
  )

  val nextSlot0 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  val nextSlot1 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  when(redirectKill) {
    // Flush all buffered frontend instructions.
  }.elsewhen(out0Valid && !disp1) {
    nextSlot0 := slot0
    nextSlot1 := slot1
  }.elsewhen(out1Valid && !disp2) {
    nextSlot0 := slot1
    when(fetchReady0 && fetchUnit.io.out(0).valid) {
      nextSlot1.valid            := true.B
      nextSlot1.fetch            := fetchIn0
      nextSlot1.fetch.predRasPtr := bpu.io.rasCheckpoint(0)
    }
  }.elsewhen(takeFetch) {
    when(fetchUnit.io.out(0).valid) {
      nextSlot0.valid            := true.B
      nextSlot0.fetch            := fetchIn0
      nextSlot0.fetch.predRasPtr := bpu.io.rasCheckpoint(0)
    }
    when(fetchUnit.io.out(1).valid) {
      nextSlot1.valid            := true.B
      nextSlot1.fetch            := fetchIn1
      nextSlot1.fetch.predRasPtr := bpu.io.rasCheckpoint(1)
    }
  }
  dispSlots(0) := nextSlot0
  dispSlots(1) := nextSlot1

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
    e.pc           := f.pc
    e.inst         := (if (p.Sim) f.inst else 0.U)
    e.len          := f.len
    e.info         := di
    e.predTaken    := f.predTaken
    e.targetAddr   := Mux(di.opClass === OpClass.csr, rawInst(f), f.predTarget)
    e.predBhtIndex := f.predBhtIndex
    e.predRasPtr   := f.predRasPtr
    e
  }
  val entry0 = dispatch(f0, di0)
  entry0.tval  := initialTval
  entry0.exc   := firstExc
  entry0.cause := Mux(
    f0.fault,
    TrapCause.InstructionAccessFault.U,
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

  val entry1 = dispatch(f1, di1)

  io.disp1           := disp1
  io.disp2           := disp2
  io.firstSerial     := firstSerial
  io.allocEntry0     := entry0
  io.allocEntry1     := entry1
  io.allocCount      := allocCount
  io.stallFetchEmpty := !out0Valid && !io.trapValid && !redirectKill
  io.stallRobFull    :=
    out0Valid && robSpace === 0.U && !io.trapValid && !redirectKill
}
