package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.isa.TrapCause

/** Expanded instruction emitted by the fetch unit. `len` is 2 or 4 bytes. */
class FetchInst(implicit p: HamshotParameter) extends Bundle {
  val pc         = UInt(32.W)
  val inst       = UInt(32.W)
  val raw        = UInt(32.W)
  val len        = UInt(3.W)
  val legal      = Bool()
  val fault      = Bool()
  val faultCause = UInt(6.W)
  val faultTval  = UInt(32.W)

  val predTaken    = Bool()
  val predTarget   = UInt(32.W)
  val predBhtIndex = UInt(p.Branch.Gshare.GhrWidth.W)
  val predRasPtr   = UInt(p.Branch.RetAddrStack.PtrWidth.W)
}

/** Synchronous redirect request; target is halfword aligned. */
class FetchRedirect extends Bundle {
  val pc = UInt(32.W)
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
  val imem           = new FetchPort
  val redirect       = Flipped(Valid(new FetchRedirect))
  val out            = Vec(2, Decoupled(new FetchInst))
  val bpuQuery       = Output(Vec(2, new BpuQuery))
  val bpuPrediction  = Input(Vec(2, new BpuPrediction))
  val bpuFetchUpdate = Output(Vec(2, Valid(new BpuFetchUpdate)))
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

  val hwEntries = RegInit(VecInit(Seq.fill(16)(0.U.asTypeOf(new Halfword))))
  val hwHead    = RegInit(0.U(4.W))
  val hwTail    = RegInit(0.U(4.W))
  val hwCount   = RegInit(0.U(5.W))

  val metaEntries = RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new FetchMeta))))
  val metaHead    = RegInit(0.U(2.W))
  val metaTail    = RegInit(0.U(2.W))
  val metaCount   = RegInit(0.U(3.W))

  val liveOutstanding = RegInit(0.U(3.W))
  val streamPc        = RegInit(p.ResetValue.U(32.W))
  val nextReqAddr     = RegInit((p.ResetValue & ~BigInt(7)).U(32.W))
  val nextReqSkip     =
    RegInit(((p.ResetValue >> 1) & BigInt(3)).U(3.W))
  val haltFetch = RegInit(false.B)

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
  val respFire    = io.imem.resp.valid && metaCount =/= 0.U
  val metaFront   = metaEntries(metaHead)
  val respCurrent = respFire && !metaFront.stale
  val respAppend  = respCurrent
  val respHalf    = Wire(Vec(4, UInt(16.W)))
  for (j <- 0 until 4) {
    respHalf(j) := io.imem.resp.bits.inst(16 * j + 15, 16 * j)
  }
  val addCount = Mux(
    respAppend,
    4.U(5.W) - Cat(0.U(2.W), metaFront.skip),
    0.U(5.W),
  )
  val hwCountEff = hwCount + addCount

  // Effective halfword stream: buffered halfwords followed immediately by the
  // appended response packet, so extraction does not wait a cycle for the
  // response register write when the buffer has a partial instruction.
  def effHalf(i: Int): Halfword = {
    val h        = Wire(new Halfword)
    val inBuf    = i.U < hwCount
    val respIdx  = metaFront.skip + (i.U(5.W) - hwCount)
    val inResp   = !inBuf && respAppend && respIdx < 4.U
    val bufIdx   = (hwHead + i.U)(3, 0)
    val respElem = Mux(respIdx < 4.U, respHalf(respIdx(1, 0)), 0.U(16.W))
    h.data := Mux(
      inBuf,
      hwEntries(bufIdx).data,
      Mux(inResp, respElem, 0.U(16.W)),
    )
    h.fault := Mux(
      inBuf,
      hwEntries(bufIdx).fault,
      inResp && io.imem.resp.bits.fault,
    )
    h
  }

  // Halfword stream extraction: up to two instructions per cycle.
  val h0 = effHalf(0)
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

  io.bpuQuery(0).pc := streamPc
  io.bpuQuery(1).pc := streamPc + firstLen

  val out0 = WireDefault(0.U.asTypeOf(new FetchInst))
  out0.pc := streamPc
  when(!faultFirst) {
    when(first32) {
      out0.inst  := Cat(h1.data, h0.data)
      out0.raw   := Cat(h1.data, h0.data)
      out0.len   := 4.U
      out0.legal := true.B
    }.otherwise {
      out0.inst  := rvc0.io.expanded
      out0.raw   := h0.data
      out0.len   := 2.U
      out0.legal := rvc0.io.legal
    }
  }.otherwise {
    out0.fault      := true.B
    out0.faultCause := TrapCause.InstructionAccessFault.U
    out0.faultTval  := streamPc
  }
  io.out(0).bits      := out0
  io.bpuQuery(0).inst := out0.inst

  val out1 = WireDefault(0.U.asTypeOf(new FetchInst))
  out1.pc := streamPc + firstLen
  when(!faultSecond) {
    when(second32) {
      when(first32) {
        out1.inst := Cat(h3.data, h2.data)
        out1.raw  := Cat(h3.data, h2.data)
      }.otherwise {
        out1.inst := Cat(h2.data, h1.data)
        out1.raw  := Cat(h2.data, h1.data)
      }
      out1.len   := 4.U
      out1.legal := true.B
    }.otherwise {
      out1.inst  := rvc1.io.expanded
      out1.raw   := Mux(first32, h2.data, h1.data)
      out1.len   := 2.U
      out1.legal := rvc1.io.legal
    }
  }.otherwise {
    out1.fault      := true.B
    out1.faultCause := TrapCause.InstructionAccessFault.U
    out1.faultTval  := streamPc + firstLen
  }
  io.out(1).bits      := out1
  io.bpuQuery(1).inst := out1.inst

  val outValid0  = !io.redirect.valid && haveFirst
  val firstCtrl  = outValid0 && !faultFirst && isCtrlInst(out0.inst)
  val pred0Taken = firstCtrl && io.bpuPrediction(0).taken
  val outValid1  = outValid0 && !faultFirst && haveSecond && !pred0Taken

  val secondCtrl = outValid1 && !faultSecond && isCtrlInst(out1.inst)
  val pred1Taken = secondCtrl && io.bpuPrediction(1).taken

  io.out(0).valid := outValid0
  io.out(1).valid := outValid1

  out0.predTaken    := pred0Taken
  out0.predTarget   := io.bpuPrediction(0).target
  out0.predBhtIndex := io.bpuPrediction(0).bhtIndex

  out1.predTaken    := pred1Taken
  out1.predTarget   := io.bpuPrediction(1).target
  out1.predBhtIndex := io.bpuPrediction(1).bhtIndex

  val pop0 = io.out(0).valid && io.out(0).ready && !io.redirect.valid
  val pop1 = pop0 && io.out(1).valid && io.out(1).ready && !io.redirect.valid

  val isBranch0 = out0.inst(6, 0) === "b1100011".U
  val isBranch1 = out1.inst(6, 0) === "b1100011".U
  io.bpuFetchUpdate(0).valid         := pop0 && isBranch0
  io.bpuFetchUpdate(0).bits.isBranch := true.B
  io.bpuFetchUpdate(0).bits.taken    := pred0Taken
  io.bpuFetchUpdate(1).valid         := pop1 && isBranch1
  io.bpuFetchUpdate(1).bits.isBranch := true.B
  io.bpuFetchUpdate(1).bits.taken    := pred1Taken

  val predRedirect0      = pop0 && pred0Taken
  val predRedirect1      = pop1 && pred1Taken
  val predRedirect       = predRedirect0 || predRedirect1
  val predRedirectTarget = Mux(
    predRedirect0,
    io.bpuPrediction(0).target,
    io.bpuPrediction(1).target,
  )
  val popBytes = Mux(pop1, firstLen + secondLen, Mux(pop0, firstLen, 0.U(4.W)))
  val popHalf  = popBytes >> 1

  val flush      = io.redirect.valid || predRedirect
  val redirectPc =
    Mux(io.redirect.valid, io.redirect.bits.pc, predRedirectTarget)
  val redirectAligned = Cat(redirectPc(31, 3), 0.U(3.W))
  val redirectSkip    = Cat(0.U(1.W), redirectPc(2, 1))
  val metaHasSpace    = metaCount < 4.U || respFire
  val reqSpace        =
    Mux(flush, metaHasSpace, metaHasSpace && projectedHalfwords <= 16.U)
  val reqAddr     = Mux(flush, redirectAligned, nextReqAddr)
  val reqSkip     = Mux(flush, redirectSkip, nextReqSkip)
  val reqPossible = reqSpace && (!haltFetch || flush)
  io.imem.req.valid     := reqPossible
  io.imem.req.bits.addr := reqAddr
  val reqFire     = reqPossible && io.imem.req.ready
  val nextHwCount = (hwCount - popHalf + addCount)(4, 0)

  when(respAppend) {
    for (j <- 0 until 4) {
      when(j.U(3.W) >= metaFront.skip) {
        val dst = (hwTail + (j.U(3.W) - metaFront.skip))(3, 0)
        hwEntries(dst).data := Mux(
          io.imem.resp.bits.fault,
          0.U,
          io.imem.resp.bits.inst(16 * j + 15, 16 * j),
        )
        hwEntries(dst).fault := io.imem.resp.bits.fault
      }
    }
  }

  // Metadata FIFO and halfword FIFO updates.
  when(reqFire) {
    metaTail    := (metaTail + 1.U)(1, 0)
    nextReqAddr := (reqAddr + 8.U)(31, 0)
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

  val redirectNextAddr =
    Mux(reqFire, (redirectAligned + 8.U)(31, 0), redirectAligned)
  val redirectNextSkip    = Mux(reqFire, 0.U(3.W), redirectSkip)
  val redirectOutstanding = Mux(reqFire, 1.U(3.W), 0.U(3.W))

  when(io.redirect.valid) {
    hwHead          := 0.U
    hwTail          := 0.U
    hwCount         := 0.U
    streamPc        := io.redirect.bits.pc
    nextReqAddr     := redirectNextAddr
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.elsewhen(predRedirect) {
    hwHead          := 0.U
    hwTail          := 0.U
    hwCount         := 0.U
    streamPc        := predRedirectTarget
    nextReqAddr     := redirectNextAddr
    nextReqSkip     := redirectNextSkip
    liveOutstanding := redirectOutstanding
    haltFetch       := false.B
  }.otherwise {
    hwHead          := (hwHead + popHalf)(3, 0)
    hwTail          := (hwTail + addCount)(3, 0)
    hwCount         := nextHwCount
    streamPc        := streamPc + popBytes
    liveOutstanding := liveOutstanding + reqFire.asUInt - respCurrent.asUInt
    when(respAppend && io.imem.resp.bits.fault) {
      haltFetch := true.B
    }
  }
}
