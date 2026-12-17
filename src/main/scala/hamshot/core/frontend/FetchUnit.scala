package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter

/** Expanded instruction emitted by the fetch unit. `len` is 2 or 4 bytes. */
class FetchInst(implicit p: HamshotParameter) extends Bundle {
  val pc    = UInt(32.W)
  val inst  = UInt(32.W)
  val raw   = UInt(16.W)
  val len   = UInt(3.W)
  val legal = Bool()
  val fault = Bool()

  val predTaken    = Bool()
  val predTarget   = UInt(32.W)
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

/** Synchronous redirect request; target is halfword aligned. */
class FetchRedirect extends Bundle {
  val pc      = UInt(32.W)
  val pcPlus2 = UInt(32.W)
  val pcPlus4 = UInt(32.W)
}

class Halfword extends Bundle {
  val data  = UInt(16.W)
  val fault = Bool()
}

class FetchMeta extends Bundle {
  val stale = Bool()
  val skip  = UInt(3.W)
}

/**
  * Fetch unit interface.
  *
  * Contract:
  * - `imem.req` is combinational from the halfword buffer occupancy and stays
  *   asserted during a redirect; a request accepted in the redirect cycle is
  *   marked stale and discarded. Up to four requests may be in flight;
  *   responses are consumed in order.
  * - `redirect` is sampled on the rising clock edge. It flushes the halfword
  *   buffer and marks all outstanding responses stale. Stale responses are
  *   still accepted in order but discarded without appending to the buffer.
  * - `out` slots and `bpuQuery` are combinational from the registered
  *   halfword buffer. Each `out` slot is Decoupled; `ready` is sampled on the
  *   rising clock edge. Slot 1 is consumed only when slot 0 is also consumed
  *   in the same cycle, so slot 1 is a dependent second transfer.
  * - `bpuPrediction` is combinational and steers the fetch stream when a
  *   predicted-taken control instruction is popped. Slot 1 is suppressed when
  *   slot 0 is predicted taken. `predTaken`/`predTarget` are carried with each
  *   emitted instruction for misprediction recovery in the core.
  */
class FetchUnitIO(implicit p: HamshotParameter) extends Bundle {
  val imem             = new FetchPort
  val redirect         = Flipped(Valid(new FetchRedirect))
  val out              = Vec(2, Decoupled(new FetchInst))
  val bpuQuery         = Output(Vec(2, new BpuQuery))
  val bpuPrediction    = Input(Vec(2, new BpuPrediction))
  val bpuFetchUpdate   = Output(Vec(2, Valid(new BpuFetchUpdate)))
  val bpuRasUpdate     = Output(Vec(2, Valid(new BpuRasUpdate)))
  val bpuRasCheckpoint = Input(
    Vec(2, UInt(p.Branch.RetAddrStack.PtrWidth.W)),
  )
}

/**
  * Pipelined 64-bit fetch unit with a halfword stream buffer.
  *
  * Fetches up to four outstanding 8-byte packets and extracts up to two
  * variable-length instructions per cycle. A response is appended in the
  * cycle its `resp` handshake completes; extraction observes appended data
  * on the following cycle. Prediction-taken instructions redirect the stream
  * when they are consumed, using the same stale-request tracking as external
  * redirects to discard in-flight responses.
  */
class FetchUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new FetchUnitIO)

  // Halfword ring buffer banked by index[1:0] so each cycle's four consecutive
  // reads and the up-to-four response writes touch each bank once.
  val hwBanks = Seq.fill(4)(
    RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new Halfword)))),
  )
  val hwHead  = RegInit(0.U(4.W))
  val hwTail  = RegInit(0.U(4.W))
  val hwCount = RegInit(0.U(5.W))

  val metaEntries = RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new FetchMeta))))
  val metaHead    = RegInit(0.U(2.W))
  val metaTail    = RegInit(0.U(2.W))
  val metaCount   = RegInit(0.U(3.W))

  val liveOutstanding = RegInit(0.U(3.W))
  val streamPc        = RegInit(p.ResetValue.U(32.W))
  val streamPcPlus2   =
    RegInit(((p.ResetValue + 2) & ((BigInt(1) << 32) - 1)).U(32.W))
  val streamPcPlus4 =
    RegInit(((p.ResetValue + 4) & ((BigInt(1) << 32) - 1)).U(32.W))
  val nextReqAddr = RegInit((p.ResetValue & ~BigInt(7)).U(32.W))
  val nextReqSkip =
    RegInit(((p.ResetValue >> 1) & BigInt(3)).U(3.W))
  val haltFetch = RegInit(false.B)

  val outQueue = Reg(Vec(4, new FetchInst))
  val outHead  = RegInit(0.U(2.W))
  val outTail  = RegInit(0.U(2.W))
  val outCount = RegInit(0.U(3.W))

  val rvc0 = Module(new RvcExpander)
  val rvc1 = Module(new RvcExpander)

  def isCtrlInst(inst: UInt): Bool =
    inst(6, 0) === "b1100011".U || inst(6, 0) === "b1101111".U ||
      inst(6, 0) === "b1100111".U

  // Fetch packet request pipeline. Each outstanding response can add up to
  // four halfwords; widen the arithmetic explicitly so the projected occupancy
  // cannot wrap in 5 bits.
  val projectedHalfwords =
    Cat(0.U(2.W), hwCount) + Cat(0.U(2.W), liveOutstanding, 0.U(2.W)) + 4.U

  // Response handshake and direct empty-buffer bypass. When the halfword
  // buffer is empty, extraction observes the incoming response in the same
  // cycle instead of waiting for the register write, cutting redirect latency.
  io.imem.resp.ready := metaCount =/= 0.U
  val respFire  = io.imem.resp.valid && metaCount =/= 0.U
  val metaFront = metaEntries(metaHead)
  val metaSkip  = Wire(UInt(3.W))
  metaSkip := metaFront.skip
  val respCurrent = respFire && !metaFront.stale
  val respAppend  = respCurrent
  val respHalf    = Wire(Vec(4, UInt(16.W)))
  for (j <- 0 until 4) {
    respHalf(j) := io.imem.resp.bits.inst(16 * j + 15, 16 * j)
  }
  val addCount = Mux(
    respAppend,
    4.U(5.W) - Cat(0.U(2.W), metaSkip),
    0.U(5.W),
  )
  val hwCountEff = hwCount + addCount

  // Read the four buffered halfwords starting at hwHead. A 4-entry bank only
  // needs a 4:1 row mux, shared by all four output slots.
  val headBank = hwHead(1, 0)
  val headRow  = hwHead(3, 2)
  val bankData = Wire(Vec(4, new Halfword))
  for (b <- 0 until 4) {
    val row = (headRow +& (b.U(2.W) < headBank).asUInt)(1, 0)
    bankData(b) := hwBanks(b)(row)
  }
  val bufHalf = Wire(Vec(4, new Halfword))
  for (i <- 0 until 4) {
    bufHalf(i) := bankData((headBank + i.U)(1, 0))
  }

  // Effective halfword stream: buffered halfwords followed immediately by the
  // appended response packet, so extraction does not wait a cycle for the
  // response register write when the buffer has a partial instruction.
  val respBase = (metaSkip(1, 0) - hwCount(1, 0))(1, 0)
  def effHalf(i: Int): Halfword = {
    val h        = Wire(new Halfword)
    val inBuf    = i.U < hwCount
    val inResp   = !inBuf && i.U(5.W) < hwCountEff
    val respElem = respHalf((respBase + i.U(2.W))(1, 0))
    h.data := Mux(
      inBuf,
      bufHalf(i).data,
      Mux(inResp, respElem, 0.U(16.W)),
    )
    h.fault := Mux(
      inBuf,
      bufHalf(i).fault,
      inResp && io.imem.resp.bits.fault,
    )
    h
  }

  // Halfword stream extraction: up to two instructions per cycle. For h0,
  // an empty buffer consumes the incoming response whenever it is current,
  // so the length decision need not wait on the full halfword-count adder.
  val h0         = Wire(new Halfword)
  val h0FromResp = hwCount === 0.U && respAppend
  h0.data := Mux(
    hwCount =/= 0.U,
    bufHalf(0).data,
    Mux(respAppend, respHalf(metaSkip(1, 0)), 0.U(16.W)),
  )
  h0.fault := Mux(
    hwCount =/= 0.U,
    bufHalf(0).fault,
    h0FromResp && io.imem.resp.bits.fault,
  )
  val h1 = effHalf(1)
  val h2 = effHalf(2)
  val h3 = effHalf(3)

  rvc0.io.inst := h0.data

  val first32    = h0.data(1, 0) === "b11".U
  val firstNeed  = Mux(first32, 2.U(3.W), 1.U(3.W))
  val haveFirst  = hwCountEff >= firstNeed
  val faultFirst = Mux(first32, h0.fault || h1.fault, h0.fault)

  val secondData = Mux(first32, h2.data, h1.data)
  rvc1.io.inst := secondData
  val second32      = secondData(1, 0) === "b11".U
  val secondHalfIdx = Mux(first32, 2.U(3.W), 1.U(3.W))
  val secondNeed    = Mux(second32, 2.U(3.W), 1.U(3.W))
  val haveSecond    = hwCountEff >= (secondHalfIdx + secondNeed)
  val faultSecond   = Mux(
    second32,
    Mux(first32, h2.fault || h3.fault, h1.fault || h2.fault),
    Mux(first32, h2.fault, h1.fault),
  )

  val firstLen  = Mux(first32, 4.U(4.W), 2.U(4.W))
  val secondLen = Mux(second32, 4.U(4.W), 2.U(4.W))

  // Decode branch-predictor control fields directly from raw instruction bits
  // so the TAGE query does not wait for the full RVC expander.
  def bpCtrl(
      is32: Bool,
      full: UInt,
      half: UInt,
  ): (Bool, Bool, Bool, Bool, UInt) = {
    val q       = half(1, 0)
    val f3      = half(15, 13)
    val rs1     = half(11, 7)
    val rs2     = half(6, 2)
    val isBr32  = full(6, 0) === "b1100011".U
    val isJl32  = full(6, 0) === "b1101111".U
    val isJr32  = full(6, 0) === "b1100111".U
    val brImm32 = Cat(
      Fill(20, full(31)),
      full(7),
      full(30, 25),
      full(11, 8),
      0.U(1.W),
    )
    val jlImm32 = Cat(
      Fill(12, full(31)),
      full(19, 12),
      full(20),
      full(30, 21),
      0.U(1.W),
    )
    val rvcJal  = q === "b01".U && (f3 === "b001".U || f3 === "b101".U)
    val rvcBr   = q === "b01".U && (f3 === "b110".U || f3 === "b111".U)
    val rvcJalr = q === "b10".U && f3 === "b100".U && rs2 === 0.U &&
      rs1 =/= 0.U
    val jImmC = Cat(
      Fill(10, half(12)),
      half(8),
      half(10, 9),
      half(6),
      half(7),
      half(2),
      half(11),
      half(5, 3),
      0.U(1.W),
    )
    val brImmC = Cat(
      Fill(24, half(12)),
      half(6, 5),
      half(2),
      half(11, 10),
      half(4, 3),
      0.U(1.W),
    )
    val jlImmC = Cat(Fill(12, jImmC(20)), jImmC(19, 1), 0.U(1.W))
    val cond   = Mux(is32, isBr32, rvcBr)
    val jal    = Mux(is32, isJl32, rvcJal)
    val jalr   = Mux(is32, isJr32, rvcJalr)
    val ret    = Mux(
      is32,
      isJr32 && (full(19, 15) === 1.U || full(19, 15) === 5.U),
      rvcJalr && (rs1 === 1.U || rs1 === 5.U),
    )
    val imm = Mux(
      is32,
      Mux(isBr32, brImm32, jlImm32),
      Mux(rvcBr, brImmC, jlImmC),
    )
    (cond, jal, jalr, ret, imm)
  }

  val out0Full = Cat(h1.data, h0.data)
  val out1Full = Mux(first32, Cat(h3.data, h2.data), Cat(h2.data, h1.data))
  val (q0Cond, q0Jal, q0Jalr, q0Ret, q0Imm) = bpCtrl(first32, out0Full, h0.data)
  val (q1Cond, q1Jal, q1Jalr, q1Ret, q1Imm) =
    bpCtrl(second32, out1Full, secondData)
  io.bpuQuery(0).pc       := streamPc
  io.bpuQuery(0).isCondBr := q0Cond
  io.bpuQuery(0).isJal    := q0Jal
  io.bpuQuery(0).isJalr   := q0Jalr
  io.bpuQuery(0).isReturn := q0Ret
  io.bpuQuery(0).imm      := q0Imm
  io.bpuQuery(1).pc       := Mux(first32, streamPcPlus4, streamPcPlus2)
  io.bpuQuery(1).isCondBr := q1Cond
  io.bpuQuery(1).isJal    := q1Jal
  io.bpuQuery(1).isJalr   := q1Jalr
  io.bpuQuery(1).isReturn := q1Ret
  io.bpuQuery(1).imm      := q1Imm

  val out0 = WireDefault(0.U.asTypeOf(new FetchInst))
  out0.pc := streamPc
  when(!faultFirst) {
    out0.raw := h0.data
    when(first32) {
      out0.inst  := Cat(h1.data, h0.data)
      out0.len   := 4.U
      out0.legal := true.B
    }.otherwise {
      out0.inst  := rvc0.io.expanded
      out0.len   := 2.U
      out0.legal := rvc0.io.legal
    }
  }.otherwise {
    out0.fault := true.B
  }
  val out1 = WireDefault(0.U.asTypeOf(new FetchInst))
  out1.pc := Mux(first32, streamPcPlus4, streamPcPlus2)
  when(!faultSecond) {
    out1.raw := secondData
    when(second32) {
      when(first32) {
        out1.inst := Cat(h3.data, h2.data)
      }.otherwise {
        out1.inst := Cat(h2.data, h1.data)
      }
      out1.len   := 4.U
      out1.legal := true.B
    }.otherwise {
      out1.inst  := rvc1.io.expanded
      out1.len   := 2.U
      out1.legal := rvc1.io.legal
    }
  }.otherwise {
    out1.fault := true.B
  }

  // Enqueue extracted instructions independently of Frontend backpressure.
  val enqSpace0  = outCount =/= 4.U
  val enqSpace1  = outCount <= 2.U
  val enq0       = !io.redirect.valid && haveFirst && enqSpace0
  val firstCtrl  = enq0 && !faultFirst && isCtrlInst(out0.inst)
  val pred0Taken = firstCtrl && io.bpuPrediction(0).taken
  val enq1       = enq0 && !faultFirst && haveSecond && !pred0Taken && enqSpace1

  val secondCtrl = enq1 && !faultSecond && isCtrlInst(out1.inst)
  val pred1Taken = secondCtrl && io.bpuPrediction(1).taken

  out0.predTaken    := pred0Taken
  out0.predTarget   := io.bpuPrediction(0).target
  out0.predBhtIndex := io.bpuPrediction(0).bhtIndex
  out1.predTaken    := pred1Taken
  out1.predTarget   := io.bpuPrediction(1).target
  out1.predBhtIndex := io.bpuPrediction(1).bhtIndex

  val out1Head = (outHead + 1.U)(1, 0)
  io.out(0).bits  := outQueue(outHead)
  io.out(1).bits  := outQueue(out1Head)
  io.out(0).valid := !io.redirect.valid && outCount =/= 0.U
  io.out(1).valid := !io.redirect.valid && outCount > 1.U
  val outPop0     = io.out(0).valid && io.out(0).ready
  val outPop1     = outPop0 && io.out(1).valid && io.out(1).ready
  val outPopCount =
    Mux(outPop1, 2.U(3.W), Mux(outPop0, 1.U(3.W), 0.U(3.W)))

  def rasCall(inst: UInt): Bool =
    (inst(6, 0) === "b1101111".U || inst(6, 0) === "b1100111".U) &&
      inst(11, 7) === 1.U
  def rasReturn(inst: UInt): Bool =
    inst(6, 0) === "b1100111".U &&
      (inst(19, 15) === 1.U || inst(19, 15) === 5.U)

  io.bpuRasUpdate(0).valid         := enq0 && !faultFirst && out0.legal
  io.bpuRasUpdate(0).bits.isCall   := rasCall(out0.inst)
  io.bpuRasUpdate(0).bits.isReturn := rasReturn(out0.inst)
  io.bpuRasUpdate(0).bits.retAddr  := out0.pc + out0.len
  io.bpuRasUpdate(1).valid         := enq1 && !faultSecond && out1.legal
  io.bpuRasUpdate(1).bits.isCall   := rasCall(out1.inst)
  io.bpuRasUpdate(1).bits.isReturn := rasReturn(out1.inst)
  io.bpuRasUpdate(1).bits.retAddr  := out1.pc + out1.len
  out0.predRasPtr                  := io.bpuRasCheckpoint(0)
  out1.predRasPtr                  := io.bpuRasCheckpoint(1)

  val isBranch0 = out0.inst(6, 0) === "b1100011".U
  val isBranch1 = out1.inst(6, 0) === "b1100011".U
  io.bpuFetchUpdate(0).valid         := enq0 && isBranch0
  io.bpuFetchUpdate(0).bits.isBranch := true.B
  io.bpuFetchUpdate(0).bits.taken    := pred0Taken
  io.bpuFetchUpdate(1).valid         := enq1 && isBranch1
  io.bpuFetchUpdate(1).bits.isBranch := true.B
  io.bpuFetchUpdate(1).bits.taken    := pred1Taken

  val predRedirect0      = enq0 && pred0Taken
  val predRedirect1      = enq1 && pred1Taken
  val predRedirect       = predRedirect0 || predRedirect1
  val predRedirectTarget = Mux(
    predRedirect0,
    io.bpuPrediction(0).target,
    io.bpuPrediction(1).target,
  )
  val predRedirectPlus2 = Mux(
    predRedirect0,
    io.bpuPrediction(0).targetPlus2,
    io.bpuPrediction(1).targetPlus2,
  )
  val predRedirectPlus4 = Mux(
    predRedirect0,
    io.bpuPrediction(0).targetPlus4,
    io.bpuPrediction(1).targetPlus4,
  )
  val predRedirectAlignedNext = Mux(
    predRedirect0,
    io.bpuPrediction(0).targetAlignedNext,
    io.bpuPrediction(1).targetAlignedNext,
  )
  // Sequential PC candidates can be computed without the TAGE result or the
  // redirect select: redirect paths override them when either is active.
  val pop0Seq      = enq0
  val out1SeqValid = !faultFirst && haveSecond && enqSpace1
  val pop1Seq      = pop0Seq && out1SeqValid
  val popBytesSeq  = Mux(
    pop1Seq,
    firstLen + secondLen,
    Mux(pop0Seq, firstLen, 0.U(4.W)),
  )
  val popHalf    = popBytesSeq >> 1
  val seqPc      = (streamPc + popBytesSeq)(31, 0)
  val seqPcPlus2 = (seqPc + 2.U)(31, 0)
  val seqPcPlus4 = (seqPc + 4.U)(31, 0)

  val flush      = io.redirect.valid || predRedirect
  val redirectPc =
    Mux(io.redirect.valid, io.redirect.bits.pc, predRedirectTarget)
  val redirectAligned     = Cat(redirectPc(31, 3), 0.U(3.W))
  val externalAlignedNext =
    Cat((io.redirect.bits.pc(31, 3) + 1.U)(28, 0), 0.U(3.W))
  val redirectAlignedNext =
    Mux(io.redirect.valid, externalAlignedNext, predRedirectAlignedNext)
  val redirectSkip = Cat(0.U(1.W), redirectPc(2, 1))
  val metaHasSpace = metaCount < 4.U || respFire
  val reqAddr      = Mux(flush, redirectAligned, nextReqAddr)
  val reqSkip      = Mux(flush, redirectSkip, nextReqSkip)
  val reqPossible  = metaHasSpace &&
    (flush || (!haltFetch && projectedHalfwords <= 16.U))
  val reqNextAddr = Mux(flush, redirectAlignedNext, (nextReqAddr + 8.U)(31, 0))
  io.imem.req.valid     := reqPossible
  io.imem.req.bits.addr := reqAddr
  val reqFire     = reqPossible && io.imem.req.ready
  val nextHwCount = (hwCount - popHalf + addCount)(4, 0)

  val respFault = io.imem.resp.bits.fault
  val tailBank  = hwTail(1, 0)
  val tailRow   = hwTail(3, 2)
  for (b <- 0 until 4) {
    val k    = (b.U(2.W) - tailBank)(1, 0)
    val j    = metaFront.skip + k
    val wr   = k < addCount(2, 0)
    val row  = (tailRow +& (b.U(2.W) < tailBank).asUInt)(1, 0)
    val data = Mux(respFault, 0.U(16.W), respHalf(j(1, 0)))
    for (r <- 0 until 4) {
      when(wr && row === r.U) {
        hwBanks(b)(r).data  := data
        hwBanks(b)(r).fault := respFault
      }
    }
  }

  // Metadata FIFO and halfword FIFO updates.
  when(reqFire) {
    metaTail    := (metaTail + 1.U)(1, 0)
    nextReqAddr := reqNextAddr
    nextReqSkip := 0.U
  }
  when(respFire) {
    metaHead := (metaHead + 1.U)(1, 0)
  }
  metaCount := metaCount - respFire.asUInt + reqFire.asUInt

  for (i <- 0 until 4) {
    when(flush) {
      metaEntries(i).stale := true.B
    }
    when(reqFire && metaTail === i.U) {
      metaEntries(i).stale := false.B
      metaEntries(i).skip  := reqSkip
    }
  }

  val flushReqFire     = metaHasSpace && io.imem.req.ready
  val redirectNextAddr =
    Mux(flushReqFire, redirectAlignedNext, redirectAligned)
  val redirectNextSkip    = Mux(flushReqFire, 0.U(3.W), redirectSkip)
  val redirectOutstanding = Mux(flushReqFire, 1.U(3.W), 0.U(3.W))

  val nextStreamPc = Mux(
    io.redirect.valid,
    io.redirect.bits.pc,
    Mux(predRedirect, predRedirectTarget, seqPc),
  )
  val nextStreamPcPlus2 = Mux(
    io.redirect.valid,
    io.redirect.bits.pcPlus2,
    Mux(predRedirect, predRedirectPlus2, seqPcPlus2),
  )
  val nextStreamPcPlus4 = Mux(
    io.redirect.valid,
    io.redirect.bits.pcPlus4,
    Mux(predRedirect, predRedirectPlus4, seqPcPlus4),
  )
  when(io.redirect.valid) {
    hwHead          := 0.U
    hwTail          := 0.U
    hwCount         := 0.U
    nextReqAddr     := redirectNextAddr
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.elsewhen(predRedirect) {
    hwHead          := 0.U
    hwTail          := 0.U
    hwCount         := 0.U
    nextReqAddr     := redirectNextAddr
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.otherwise {
    hwHead          := (hwHead + popHalf)(3, 0)
    hwTail          := (hwTail + addCount)(3, 0)
    hwCount         := nextHwCount
    liveOutstanding := liveOutstanding + reqFire.asUInt - respCurrent.asUInt
    when(respAppend && io.imem.resp.bits.fault) {
      haltFetch := true.B
    }
  }
  streamPc      := nextStreamPc
  streamPcPlus2 := nextStreamPcPlus2
  streamPcPlus4 := nextStreamPcPlus4

  val enqCount = enq0.asUInt +& enq1.asUInt
  when(io.redirect.valid) {
    outHead  := 0.U
    outTail  := 0.U
    outCount := 0.U
  }.otherwise {
    when(enq0)(outQueue(outTail) := out0)
    when(enq1) {
      outQueue((outTail + 1.U)(1, 0)) := out1
    }
    outTail  := (outTail + enqCount)(1, 0)
    outHead  := (outHead + outPopCount)(1, 0)
    outCount := outCount + Cat(0.U(1.W), enqCount) - outPopCount
  }
}
