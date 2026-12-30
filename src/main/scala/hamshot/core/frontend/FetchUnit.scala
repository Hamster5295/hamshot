package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameters
import hamshot.core.frontend.branch._

/** Expanded instruction emitted by the fetch unit. `len` is 2 or 4 bytes. */
class FetchInst(implicit p: HamshotParameters[_]) extends Bundle {
  val pc        = UInt(32.W)
  val inst      = UInt(32.W)
  val raw       = UInt(16.W)
  val len       = UInt(3.W)
  val legal     = Bool()
  val fault     = Bool()
  val faultPage = Bool()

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
  val data      = UInt(16.W)
  val fault     = Bool()
  val pageFault = Bool()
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
class FetchUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
  val imem             = new FetchPort
  val redirect         = Flipped(Valid(new FetchRedirect))
  val out              = Vec(2, Decoupled(new FetchInst))
  val bpuQuery         = Output(Vec(3, new BpuQuery))
  val bpuPrediction    = Input(Vec(3, new BpuPrediction))
  val bpuFetchUpdate   = Output(Vec(2, Valid(new BpuFetchUpdate)))
  val bpuRasUpdate     = Output(Vec(2, Valid(new BpuRasUpdate)))
  val bpuRasCheckpoint = Input(
    Vec(2, UInt(p.Branch.RetAddrStack.PtrWidth.W)),
  )
  val l1Flush      = Output(Bool())
  val l1FlushReady = Input(Bool())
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
class FetchUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new FetchUnitIO)

  // Fetch State

  // Halfword ring buffer banked by index[1:0] so each cycle's four consecutive
  // reads and the up-to-four response writes touch each bank once.
  val hwBanks = Seq.fill(4)(
    RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new Halfword)))),
  )
  val hwHead  = RegInit(0.U(4.W))
  val hwTail  = RegInit(0.U(4.W))
  val hwCount = RegInit(0.U(5.W))

  val liveOutstanding = RegInit(0.U(3.W))
  val streamPc        = RegInit(p.ResetValue.U(32.W))
  // In ASIC SRAM mode, derive the +2/+4 query PCs combinationally from
  // streamPc so the next-PC logic does not drive three 32-bit registers.
  private val streamPcPlus2Reg =
    if (!p.UseSram) {
      Some(RegInit(((p.ResetValue + 2) & ((BigInt(1) << 32) - 1)).U(32.W)))
    } else {
      None
    }
  private val streamPcPlus4Reg =
    if (!p.UseSram) {
      Some(RegInit(((p.ResetValue + 4) & ((BigInt(1) << 32) - 1)).U(32.W)))
    } else {
      None
    }
  val streamPcPlus2 = streamPcPlus2Reg.getOrElse((streamPc + 2.U)(31, 0))
  val streamPcPlus4 = streamPcPlus4Reg.getOrElse((streamPc + 4.U)(31, 0))
  val nextReqAddr   = RegInit((p.ResetValue & ~BigInt(7)).U(32.W))
  val nextReqSkip   =
    RegInit(((p.ResetValue >> 1) & BigInt(3)).U(3.W))
  val haltFetch = RegInit(false.B)

  private val outputQueue = Module(new FetchOutputQueue)
  private val metaQueue   = Module(new FetchMetaQueue)

  val rvc0 = Module(new RvcExpander)
  val rvc1 = Module(new RvcExpander)

  def isCtrlInst(inst: UInt): Bool =
    inst(6, 0) === "b1100011".U || inst(6, 0) === "b1101111".U ||
      inst(6, 0) === "b1100111".U

  // Request Pipeline

  // Fetch packet request pipeline. Each outstanding response can add up to
  // four halfwords; widen the arithmetic explicitly so the projected occupancy
  // cannot wrap in 5 bits.
  val projectedHalfwords =
    Cat(0.U(2.W), hwCount) + Cat(0.U(2.W), liveOutstanding, 0.U(2.W)) + 4.U

  // Response Handshake

  // Response handshake and direct empty-buffer bypass. When the halfword
  // buffer is empty, extraction observes the incoming response in the same
  // cycle instead of waiting for the register write, cutting redirect latency.
  io.imem.resp.ready := metaQueue.io.count =/= 0.U
  val respFire  = io.imem.resp.valid && metaQueue.io.count =/= 0.U
  val metaFront = metaQueue.io.front
  val metaSkip  = Wire(UInt(3.W))
  metaSkip := metaFront.skip
  val respCurrent   = respFire && !metaFront.stale
  val respAppend    = respCurrent
  val respPageFault = io.imem.resp.bits.fault && io.imem.resp.bits.pageFault
  val respHalf      = Wire(Vec(4, UInt(16.W)))
  for (j <- 0 until 4) {
    respHalf(j) := io.imem.resp.bits.inst(16 * j + 15, 16 * j)
  }
  val addCount = Mux(
    respAppend,
    4.U(5.W) - Cat(0.U(2.W), metaSkip),
    0.U(5.W),
  )

  // Halfword Buffer Read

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

  // Effective Halfword Stream

  // Effective halfword stream: buffered halfwords followed immediately by the
  // appended response packet, so extraction does not wait a cycle for the
  // response register write when the buffer has a partial instruction.
  val respBase = (metaSkip(1, 0) - hwCount(1, 0))(1, 0)
  def effHalf(i: Int): Halfword = {
    val h        = Wire(new Halfword)
    val inBuf    = i.U < hwCount
    val respElem = respHalf((respBase + i.U(2.W))(1, 0))
    h.data  := Mux(inBuf, bufHalf(i).data, respElem)
    h.fault := Mux(
      inBuf,
      bufHalf(i).fault,
      respAppend && io.imem.resp.bits.fault,
    )
    h.pageFault := Mux(
      inBuf,
      bufHalf(i).pageFault,
      respAppend && respPageFault,
    )
    h
  }

  // Instruction Extraction

  // Halfword stream extraction: up to two instructions per cycle. For h0,
  // an empty buffer consumes the incoming response whenever it is current,
  // so the length decision need not wait on the full halfword-count adder.
  val h0         = Wire(new Halfword)
  val h0FromResp = hwCount === 0.U && respAppend
  h0.data := Mux(
    hwCount =/= 0.U,
    bufHalf(0).data,
    respHalf(metaSkip(1, 0)),
  )
  h0.fault := Mux(
    hwCount =/= 0.U,
    bufHalf(0).fault,
    h0FromResp && io.imem.resp.bits.fault,
  )
  h0.pageFault := Mux(
    hwCount =/= 0.U,
    bufHalf(0).pageFault,
    h0FromResp && respPageFault,
  )
  val h1 = effHalf(1)
  val h2 = effHalf(2)
  val h3 = effHalf(3)

  rvc0.io.inst := h0.data

  val hwCountSmall = hwCount(2, 0)
  val hwGe2        = hwCount(4, 1).orR
  val hwGe3        = hwCount(4, 2).orR || hwCountSmall === 3.U
  val hwGe4        = hwCount(4, 2).orR
  val first32      = h0.data(1, 0) === "b11".U
  val haveFirst16  = hwCount =/= 0.U || respAppend
  val haveFirst32  = hwGe2 ||
    (respAppend && (hwCount =/= 0.U || metaSkip =/= 3.U))
  val haveFirst      = Mux(first32, haveFirst32, haveFirst16)
  val faultFirst     = Mux(first32, h0.fault || h1.fault, h0.fault)
  val pageFaultFirst = Mux(first32, h0.pageFault || h1.pageFault, h0.pageFault)

  val secondData = Mux(first32, h2.data, h1.data)
  rvc1.io.inst := secondData
  val second32    = secondData(1, 0) === "b11".U
  val haveSecond2 = hwGe2 ||
    (respAppend && metaSkip <= (hwCountSmall + 2.U(3.W)))
  val haveSecond3 = hwGe3 ||
    (respAppend && metaSkip <= (hwCountSmall + 1.U(3.W)))
  val haveSecond4 = hwGe4 || (respAppend && metaSkip <= hwCountSmall)
  val haveSecond  = Mux(
    first32 && second32,
    haveSecond4,
    Mux(first32 || second32, haveSecond3, haveSecond2),
  )
  val faultSecond = Mux(
    second32,
    Mux(first32, h2.fault || h3.fault, h1.fault || h2.fault),
    Mux(first32, h2.fault, h1.fault),
  )
  val pageFaultSecond = Mux(
    second32,
    Mux(first32, h2.pageFault || h3.pageFault, h1.pageFault || h2.pageFault),
    Mux(first32, h2.pageFault, h1.pageFault),
  )

  val firstLen  = Mux(first32, 4.U(4.W), 2.U(4.W))
  val secondLen = Mux(second32, 4.U(4.W), 2.U(4.W))

  // Branch Predictor Hints

  // Decode branch-predictor control fields directly from raw instruction bits
  // so the TAGE query does not wait for the full RVC expander.
  def bpCtrl(
      is32: Bool,
      full: UInt,
      half: UInt,
  ): (Bool, Bool, Bool, Bool, Bool) = {
    val q       = half(1, 0)
    val f3      = half(15, 13)
    val rs1     = half(11, 7)
    val rs2     = half(6, 2)
    val isBr32  = full(6, 0) === "b1100011".U
    val isJl32  = full(6, 0) === "b1101111".U
    val isJr32  = full(6, 0) === "b1100111".U
    val rvcJal  = q === "b01".U && (f3 === "b001".U || f3 === "b101".U)
    val rvcBr   = q === "b01".U && (f3 === "b110".U || f3 === "b111".U)
    val rvcJalr = q === "b10".U && f3 === "b100".U && rs2 === 0.U &&
      rs1 =/= 0.U
    val cond = Mux(is32, isBr32, rvcBr)
    val jal  = Mux(is32, isJl32, rvcJal)
    val jalr = Mux(is32, isJr32, rvcJalr)
    val ret  = Mux(
      is32,
      isJr32 && (full(19, 15) === 1.U || full(19, 15) === 5.U),
      rvcJalr && (rs1 === 1.U || rs1 === 5.U),
    )
    val call = Mux(
      is32,
      (isJl32 || isJr32) && full(11, 7) === 1.U,
      (q === "b01".U && f3 === "b001".U) ||
        (q === "b10".U && f3 === "b100".U && half(12) && rs2 === 0.U &&
          rs1 =/= 0.U),
    )
    (cond, jal, jalr, ret, call)
  }

  // Output Formation

  val out0Full = Cat(h1.data, h0.data)
  val out1Full = Mux(first32, Cat(h3.data, h2.data), Cat(h2.data, h1.data))
  val (q0Cond, q0Jal, q0Jalr, q0Ret, q0Call) =
    bpCtrl(first32, out0Full, h0.data)
  val (q1Cond, q1Jal, q1Jalr, q1Ret, q1Call) =
    bpCtrl(second32, out1Full, secondData)
  io.bpuQuery(0).pc := streamPc
  io.bpuQuery(1).pc := streamPcPlus2
  io.bpuQuery(2).pc := streamPcPlus4

  val out0 = WireDefault(0.U.asTypeOf(new FetchInst))
  out0.pc   := streamPc
  out0.raw  := Mux(faultFirst, 0.U, h0.data)
  out0.inst := Mux(
    faultFirst,
    0.U,
    Mux(first32, Cat(h1.data, h0.data), rvc0.io.expanded),
  )
  out0.len   := Mux(faultFirst, 0.U, Mux(first32, 4.U, 2.U))
  out0.legal := Mux(faultFirst, false.B, Mux(first32, true.B, rvc0.io.legal))
  out0.fault := faultFirst
  out0.faultPage := Mux(faultFirst, pageFaultFirst, false.B)

  val out1 = WireDefault(0.U.asTypeOf(new FetchInst))
  out1.pc   := Mux(first32, streamPcPlus4, streamPcPlus2)
  out1.raw  := Mux(faultSecond, 0.U, secondData)
  out1.inst := Mux(
    faultSecond,
    0.U,
    Mux(
      second32,
      Mux(first32, Cat(h3.data, h2.data), Cat(h2.data, h1.data)),
      rvc1.io.expanded,
    ),
  )
  out1.len   := Mux(faultSecond, 0.U, Mux(second32, 4.U, 2.U))
  out1.legal := Mux(faultSecond, false.B, Mux(second32, true.B, rvc1.io.legal))
  out1.fault := faultSecond
  out1.faultPage := Mux(faultSecond, pageFaultSecond, false.B)

  // Prediction & RAS Updates

  // Enqueue extracted instructions independently of Frontend backpressure.
  val enqSpace0  = outputQueue.io.space(0)
  val enqSpace1  = outputQueue.io.space(1)
  val enq0       = !io.redirect.valid && haveFirst && enqSpace0
  val pred0Taken = enq0 && !faultFirst && io.bpuPrediction(0).taken
  val enq1       = enq0 && !faultFirst && haveSecond && !pred0Taken && enqSpace1

  val pred0      = io.bpuPrediction(0)
  val pred1      = Mux(first32, io.bpuPrediction(2), io.bpuPrediction(1))
  val pred1Taken = enq1 && !faultSecond && pred1.taken

  out0.predTaken    := pred0Taken
  out0.predTarget   := pred0.target
  out0.predBhtIndex := pred0.bhtIndex
  out1.predTaken    := pred1Taken
  out1.predTarget   := pred1.target
  out1.predBhtIndex := pred1.bhtIndex

  io.bpuRasUpdate(0).valid         := enq0 && !faultFirst
  io.bpuRasUpdate(0).bits.isCall   := q0Call
  io.bpuRasUpdate(0).bits.isReturn := q0Ret
  io.bpuRasUpdate(0).bits.retAddr  := out0.pc + out0.len
  io.bpuRasUpdate(1).valid         := enq1 && !faultSecond
  io.bpuRasUpdate(1).bits.isCall   := q1Call
  io.bpuRasUpdate(1).bits.isReturn := q1Ret
  io.bpuRasUpdate(1).bits.retAddr  := out1.pc + out1.len
  out0.predRasPtr                  := io.bpuRasCheckpoint(0)
  out1.predRasPtr                  := io.bpuRasCheckpoint(1)

  val isBranch0 = q0Cond
  val isBranch1 = q1Cond
  io.bpuFetchUpdate(0).valid         := enq0 && isBranch0
  io.bpuFetchUpdate(0).bits.isBranch := true.B
  io.bpuFetchUpdate(0).bits.taken    := pred0Taken
  io.bpuFetchUpdate(1).valid         := enq1 && isBranch1
  io.bpuFetchUpdate(1).bits.isBranch := true.B
  io.bpuFetchUpdate(1).bits.taken    := pred1Taken

  // Prediction Redirect

  // Speculative fetch redirect only needs to know which instructions will be
  // presented and whether they fit. Faulting instructions are still enqueued
  // with their fault and will trap in order; speculative fetches after the
  // redirect are discarded by that trap. Removing the fault-select muxes and
  // serial enq0 path shortens the response-to-redirect cone.
  val predRedirect = haveFirst && enqSpace0 && (
    pred0.taken ||
      (haveSecond && enqSpace1 && pred1.taken)
  )
  val pred0Wins          = pred0.taken
  val predRedirectTarget = Mux(pred0Wins, pred0.target, pred1.target)
  val predRedirectPlus2  =
    Mux(pred0Wins, pred0.targetPlus2, pred1.targetPlus2)
  val predRedirectPlus4 =
    Mux(pred0Wins, pred0.targetPlus4, pred1.targetPlus4)
  val predRedirectAlignedNext =
    if (!p.UseSram) {
      Mux(pred0Wins, pred0.targetAlignedNext, pred1.targetAlignedNext)
    } else {
      0.U(32.W)
    }

  // Sequential PC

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
  val popHalf = popBytesSeq >> 1
  // The response-valid path can arrive late. Precompute all possible
  // sequential PC offsets from the registered stream PC, then select with the
  // short pop-length result instead of putting a 32-bit carry chain behind it.
  val pcOffset = (0 to 6).map(i => (streamPc + (2 * i).U)(31, 0))
  def seqPcFor(extra: Int): UInt = {
    val choices = (0 to 4).map(i => (2 * i).U(4.W) -> pcOffset(i + extra / 2))
    MuxLookup(popBytesSeq, pcOffset(extra / 2))(choices)
  }
  val seqPc      = seqPcFor(0)
  val seqPcPlus2 = seqPcFor(2)
  val seqPcPlus4 = seqPcFor(4)

  // Redirect & Request Control

  val flush   = io.redirect.valid || predRedirect
  val cacheOn = p.L1Cache.I.Enabled
  io.l1Flush := flush
  val flushGranted = cacheOn.B && flush && io.l1FlushReady
  val redirectPc   =
    Mux(io.redirect.valid, io.redirect.bits.pc, predRedirectTarget)
  val redirectAligned     = Cat(redirectPc(31, 3), 0.U(3.W))
  val redirectAlignedNext =
    if (!p.UseSram) {
      val externalAlignedNext =
        Cat((io.redirect.bits.pc(31, 3) + 1.U)(28, 0), 0.U(3.W))
      Mux(io.redirect.valid, externalAlignedNext, predRedirectAlignedNext)
    } else {
      redirectAligned
    }
  val redirectSkip = Cat(0.U(1.W), redirectPc(2, 1))
  val metaSpace    = metaQueue.io.count < 4.U || io.imem.resp.valid
  // In ASIC SRAM mode, defer the redirect +8 increment to the next cycle's
  // registered address path so the response-to-redirect cone does not include
  // the 29-bit incrementer. `reqAddrOffset` marks that the next request is at
  // nextReqAddr+8 because the redirect request already fired.
  val reqAddrOffset =
    if (p.UseSram) Some(RegInit(false.B)) else None
  val nextReqAddrPlus8 =
    if (p.UseSram) Some((nextReqAddr + 8.U)(31, 0)) else None
  val reqAddr =
    if (p.UseSram) {
      Mux(
        flush,
        redirectAligned,
        Mux(reqAddrOffset.get, nextReqAddrPlus8.get, nextReqAddr),
      )
    } else {
      Mux(flush, redirectAligned, nextReqAddr)
    }
  val reqSkip = Mux(flush, redirectSkip, nextReqSkip)
  // On a redirect the normal occupancy check is replaced by the redirect
  // availability check; select between the two precomputed conditions instead
  // of serializing flush through grant/space logic into reqFire.
  val flushPossible =
    if (cacheOn) io.l1FlushReady || metaSpace else metaSpace
  val normalPossible =
    metaSpace && !haltFetch && projectedHalfwords <= 16.U
  val reqPossible = Mux(flush, flushPossible, normalPossible)
  io.imem.req.valid     := reqPossible
  io.imem.req.bits.addr := reqAddr
  val reqFire     = reqPossible && io.imem.req.ready
  val nextHwCount = (hwCount - popHalf + addCount)(4, 0)

  // Halfword Buffer Write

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
        hwBanks(b)(r).data      := data
        hwBanks(b)(r).fault     := respFault
        hwBanks(b)(r).pageFault := respFault && respPageFault
      }
    }
  }

  // Metadata FIFO

  // Metadata FIFO and halfword FIFO updates.
  metaQueue.io.flush        := io.redirect.valid
  metaQueue.io.flushGranted := flushGranted
  metaQueue.io.push         := reqFire
  metaQueue.io.pushSkip     := reqSkip
  metaQueue.io.pop          := respFire

  // Stream State Update

  // In a redirect cycle reqPossible reduces to metaHasSpace, so reqFire is
  // the same as a flush-only fire decision.
  val redirectNextAddr =
    if (p.UseSram) redirectAligned
    else Mux(reqFire, redirectAlignedNext, redirectAligned)
  val redirectNextSkip    = Mux(reqFire, 0.U(3.W), redirectSkip)
  val redirectOutstanding = Mux(reqFire, 1.U(3.W), 0.U(3.W))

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
    hwHead      := 0.U
    hwTail      := 0.U
    hwCount     := 0.U
    nextReqAddr := redirectNextAddr
    if (p.UseSram) {
      reqAddrOffset.get := reqFire
    }
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.elsewhen(predRedirect) {
    hwHead      := 0.U
    hwTail      := 0.U
    hwCount     := 0.U
    nextReqAddr := redirectNextAddr
    if (p.UseSram) {
      reqAddrOffset.get := reqFire
    }
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.otherwise {
    hwHead          := (hwHead + popHalf)(3, 0)
    hwTail          := (hwTail + addCount)(3, 0)
    hwCount         := nextHwCount
    liveOutstanding := liveOutstanding + reqFire.asUInt - respCurrent.asUInt
    when(reqFire) {
      if (p.UseSram) {
        nextReqAddr := nextReqAddrPlus8.get
      } else {
        nextReqAddr := (nextReqAddr + 8.U)(31, 0)
      }
      nextReqSkip := 0.U
    }
    when(respAppend && io.imem.resp.bits.fault) {
      haltFetch := true.B
    }
  }
  streamPc := nextStreamPc
  streamPcPlus2Reg.foreach(_ := nextStreamPcPlus2)
  streamPcPlus4Reg.foreach(_ := nextStreamPcPlus4)

  // Output Queue Wiring

  outputQueue.io.flush       := io.redirect.valid
  outputQueue.io.enqValid(0) := enq0
  outputQueue.io.enqValid(1) := enq1
  outputQueue.io.enqBits(0)  := out0
  outputQueue.io.enqBits(1)  := out1
  io.out <> outputQueue.io.out
}
