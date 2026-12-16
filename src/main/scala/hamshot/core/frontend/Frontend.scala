package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.RatEntry
import hamshot.core.rob.RobConfig
import hamshot.core.rob.RobEntry
import hamshot.core.rob.SourceInfo
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.isa.TrapCause

class FrontendIO(implicit p: HamshotParameter) extends Bundle {
  val imem = new FetchPort

  val robEntries      = Input(Vec(RobConfig.Depth, new RobEntry))
  val ratView         = Input(Vec(32, new RatEntry))
  val fratView        = Input(Vec(32, new RatEntry))
  val head            = Input(UInt(RobConfig.IdxWidth.W))
  val tail            = Input(UInt(RobConfig.IdxWidth.W))
  val count           = Input(UInt(RobConfig.CountWidth.W))
  val serializeActive = Input(Bool())

  val intReadAddr = Output(Vec(4, UInt(5.W)))
  val fpReadAddr  = Output(Vec(6, UInt(5.W)))
  val intReadData = Input(Vec(4, UInt(32.W)))
  val fpReadData  = Input(Vec(6, UInt(32.W)))

  val csrMstatusFS = Input(UInt(2.W))
  val csrFrm       = Input(UInt(3.W))
  val irqValid     = Input(Bool())

  val trapValid         = Input(Bool())
  val trapPc            = Input(UInt(32.W))
  val branchFlush       = Input(Bool())
  val branchFlushTarget = Input(UInt(32.W))
  val mretExec          = Input(Bool())
  val mretPc            = Input(UInt(32.W))
  val fenceiExec        = Input(Bool())

  val lsuMemIdle = Input(Bool())
  val mduIdle    = Input(Bool())
  val bpuUpdate  = Input(Valid(new BpuUpdate))
  val bhtUpdate  = Input(Vec(2, Valid(new BpuBhtUpdate)))
  val bpuRecover = Input(Valid(new BpuRecover))

  val disp1       = Output(Bool())
  val disp2       = Output(Bool())
  val firstSerial = Output(Bool())
  val allocEntry0 = Output(new RobEntry)
  val allocEntry1 = Output(new RobEntry)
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
  * Decode/fetch inputs are captured into a two-slot dispatch stage. Integer
  * register file reads are combinational; when only slot 1 survives a dispatch
  * cycle it is shifted to slot 0 and re-read before dispatch.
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

  val headEntry = io.robEntries(io.head)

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

  def resolveSource(
      use:        Bool,
      addr:       UInt,
      regData:    UInt,
      bypassEn:   Bool = false.B,
      bypassAddr: UInt = 0.U,
      bypassTag:  UInt = 0.U,
  ): SourceInfo = {
    val src      = Wire(new SourceInfo)
    val mapId    = Wire(UInt(RobConfig.IdxWidth.W))
    val mapValid = Wire(Bool())
    val robDone  = Wire(Bool())
    val robValue = Wire(UInt(32.W))
    val map      = Wire(new RatEntry)
    map      := io.ratView(addr)
    mapId    := map.id
    mapValid := map.valid
    dontTouch(mapId)
    val robEntry = io.robEntries(mapId)
    robDone   := robEntry.done
    robValue  := robEntry.result
    src.ready := true.B
    src.value := regData
    src.tag   := 0.U
    when(use) {
      src.tag := mapId
      when(mapValid) {
        src.ready := false.B
        src.value := 0.U
        when(robDone) {
          src.ready := true.B
          src.value := robValue
        }
      }
      when(bypassEn && addr === bypassAddr) {
        src.ready := false.B
        src.value := 0.U
        src.tag   := bypassTag
      }
    }
    src
  }

  def resolveFpSource(
      use:        Bool,
      addr:       UInt,
      regData:    UInt,
      bypassEn:   Bool = false.B,
      bypassAddr: UInt = 0.U,
      bypassTag:  UInt = 0.U,
  ): SourceInfo = {
    val src      = Wire(new SourceInfo)
    val mapId    = Wire(UInt(RobConfig.IdxWidth.W))
    val mapValid = Wire(Bool())
    val robDone  = Wire(Bool())
    val robValue = Wire(UInt(32.W))
    val map      = Wire(new RatEntry)
    map      := io.fratView(addr)
    mapId    := map.id
    mapValid := map.valid
    dontTouch(mapId)
    val robEntry = io.robEntries(mapId)
    robDone   := robEntry.done
    robValue  := robEntry.result
    src.ready := true.B
    src.value := regData
    src.tag   := 0.U
    when(use) {
      src.tag := mapId
      when(mapValid) {
        src.ready := false.B
        src.value := 0.U
        when(robDone) {
          src.ready := true.B
          src.value := robValue
        }
      }
      when(bypassEn && addr === bypassAddr) {
        src.ready := false.B
        src.value := 0.U
        src.tag   := bypassTag
      }
    }
    src
  }

  val slot0IntBypass = di0.writeRd && di0.rd =/= 0.U
  val slot0FpBypass  = di0.writeFpRd && di0.rd =/= 0.U

  val src1_0 = resolveSource(di0.useRs1, di0.rs1, io.intReadData(0))
  val src2_0 = resolveSource(di0.useRs2, di0.rs2, io.intReadData(1))
  val src1_1 = resolveSource(
    di1.useRs1,
    di1.rs1,
    io.intReadData(2),
    slot0IntBypass,
    di0.rd,
    io.tail,
  )
  val src2_1 = resolveSource(
    di1.useRs2,
    di1.rs2,
    io.intReadData(3),
    slot0IntBypass,
    di0.rd,
    io.tail,
  )

  val fpSrc1_0 = WireDefault(0.U.asTypeOf(new SourceInfo))
  val fpSrc2_0 = WireDefault(0.U.asTypeOf(new SourceInfo))
  val fpSrc3_0 = WireDefault(0.U.asTypeOf(new SourceInfo))
  val fpSrc1_1 = WireDefault(0.U.asTypeOf(new SourceInfo))
  val fpSrc2_1 = WireDefault(0.U.asTypeOf(new SourceInfo))
  val fpSrc3_1 = WireDefault(0.U.asTypeOf(new SourceInfo))
  if (p.ExtF) {
    fpSrc1_0 := resolveFpSource(di0.useFpRs1, di0.rs1, io.fpReadData(0))
    fpSrc2_0 := resolveFpSource(di0.useFpRs2, di0.rs2, io.fpReadData(1))
    fpSrc3_0 := resolveFpSource(di0.useFpRs3, di0.rs3, io.fpReadData(2))
    fpSrc1_1 := resolveFpSource(
      di1.useFpRs1,
      di1.rs1,
      io.fpReadData(3),
      slot0FpBypass,
      di0.rd,
      io.tail,
    )
    fpSrc2_1 := resolveFpSource(
      di1.useFpRs2,
      di1.rs2,
      io.fpReadData(4),
      slot0FpBypass,
      di0.rd,
      io.tail,
    )
    fpSrc3_1 := resolveFpSource(
      di1.useFpRs3,
      di1.rs3,
      io.fpReadData(5),
      slot0FpBypass,
      di0.rd,
      io.tail,
    )
  }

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
  val robSpace     = RobConfig.Depth.U - io.count
  val dispatchBase =
    out0Valid && !io.serializeActive && !redirectValid && !io.irqValid
  val disp1      = dispatchBase && robSpace >= 1.U
  val disp2      = disp1 && !firstSerial && secondEligible && robSpace >= 2.U
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  val consume0        = disp1
  val consume1        = disp2
  val slot1Remains    = out1Valid && !consume1
  val stageEmptyAfter =
    !out0Valid || (consume0 && (!out1Valid || consume1))
  val takeFetch   = !redirectValid && stageEmptyAfter
  val shiftFetch  = !redirectValid && consume0 && slot1Remains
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
      Mux(io.fenceiExec, headEntry.pc + headEntry.len, io.mretPc),
    ),
  )

  val nextSlot0 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  val nextSlot1 = WireDefault(0.U.asTypeOf(new FrontendSlot))
  when(redirectValid) {
    // Flush all buffered frontend instructions.
  }.elsewhen(out0Valid && !consume0) {
    nextSlot0 := slot0
    nextSlot1 := slot1
  }.elsewhen(slot1Remains) {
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

  // Integer register file reads take one cycle: issue the addresses for the
  // slots that will be at the dispatch head next cycle.
  io.intReadAddr(0) := nextSlot0.fetch.inst(19, 15)
  io.intReadAddr(1) := nextSlot0.fetch.inst(24, 20)
  io.intReadAddr(2) := nextSlot1.fetch.inst(19, 15)
  io.intReadAddr(3) := nextSlot1.fetch.inst(24, 20)

  // Floating-point register file reads remain combinational and track the
  // current dispatch slots.
  if (p.ExtF) {
    io.fpReadAddr(0) := di0.rs1
    io.fpReadAddr(1) := di0.rs2
    io.fpReadAddr(2) := di0.rs3
    io.fpReadAddr(3) := di1.rs1
    io.fpReadAddr(4) := di1.rs2
    io.fpReadAddr(5) := di1.rs3
  } else {
    io.fpReadAddr := 0.U.asTypeOf(Vec(6, UInt(5.W)))
  }

  val entry0 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry0.valid     := true.B
  entry0.done      := false.B
  entry0.pc        := f0.pc
  entry0.inst      := (if (p.Sim) f0.inst else 0.U(32.W))
  entry0.len       := f0.len
  entry0.info      := di0
  entry0.src1Ready := src1_0.ready
  entry0.src2Ready := src2_0.ready
  val initialTval = Mux(
    f0.fault,
    f0.pc,
    Mux(
      firstSysTrap,
      Mux(di0.systemOp === SystemOp.ebreak, f0.pc, 0.U),
      rawInst(f0),
    ),
  )
  entry0.src1Val     := src1_0.value
  entry0.result      := initialTval
  entry0.src2Val     := src2_0.value
  entry0.src1Tag     := src1_0.tag
  entry0.src2Tag     := src2_0.tag
  entry0.fpSrc1Ready := fpSrc1_0.ready
  entry0.fpSrc2Ready := fpSrc2_0.ready
  entry0.fpSrc3Ready := fpSrc3_0.ready
  entry0.fpSrc1Val   := fpSrc1_0.value
  entry0.fpSrc2Val   := fpSrc2_0.value
  entry0.fpSrc3Val   := fpSrc3_0.value
  entry0.fpSrc1Tag   := fpSrc1_0.tag
  entry0.fpSrc2Tag   := fpSrc2_0.tag
  entry0.fpSrc3Tag   := fpSrc3_0.tag
  entry0.predTaken   := f0.predTaken
  entry0.targetAddr  :=
    Mux(di0.opClass === OpClass.csr, rawInst(f0), f0.predTarget)
  entry0.predBhtIndex := f0.predBhtIndex
  entry0.predRasPtr   := f0.predRasPtr
  entry0.exc          := firstExc
  entry0.cause        := Mux(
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

  val entry1 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry1.valid       := true.B
  entry1.pc          := f1.pc
  entry1.inst        := (if (p.Sim) f1.inst else 0.U(32.W))
  entry1.len         := f1.len
  entry1.info        := di1
  entry1.src1Ready   := src1_1.ready
  entry1.src2Ready   := src2_1.ready
  entry1.src1Val     := src1_1.value
  entry1.src2Val     := src2_1.value
  entry1.src1Tag     := src1_1.tag
  entry1.src2Tag     := src2_1.tag
  entry1.fpSrc1Ready := fpSrc1_1.ready
  entry1.fpSrc2Ready := fpSrc2_1.ready
  entry1.fpSrc3Ready := fpSrc3_1.ready
  entry1.fpSrc1Val   := fpSrc1_1.value
  entry1.fpSrc2Val   := fpSrc2_1.value
  entry1.fpSrc3Val   := fpSrc3_1.value
  entry1.fpSrc1Tag   := fpSrc1_1.tag
  entry1.fpSrc2Tag   := fpSrc2_1.tag
  entry1.fpSrc3Tag   := fpSrc3_1.tag
  entry1.predTaken   := f1.predTaken
  entry1.targetAddr  :=
    Mux(di1.opClass === OpClass.csr, rawInst(f1), f1.predTarget)
  entry1.predBhtIndex := f1.predBhtIndex
  entry1.predRasPtr   := f1.predRasPtr

  io.disp1           := disp1
  io.disp2           := disp2
  io.firstSerial     := firstSerial
  io.allocEntry0     := entry0
  io.allocEntry1     := entry1
  io.allocCount      := allocCount
  io.stallFetchEmpty := !out0Valid && !io.trapValid && !io.branchFlush
  io.stallRobFull    :=
    out0Valid && robSpace === 0.U && !io.trapValid && !io.branchFlush
}
