package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.OpClass

class RobIO(implicit p: HamshotParameter) extends Bundle {
  val alloc           = Input(Vec(2, Valid(new DispatchEntry)))
  val firstSerial     = Input(Bool())
  val comp            = Input(Vec(3, new Completion))
  val mulDone         = Input(Valid(UInt(RobConfig.IdxWidth.W)))
  val trapValid       = Input(Bool())
  val trapPc          = Input(UInt(32.W))
  val branchFlush     = Input(Bool())
  val branchFlushIdx  = Input(UInt(RobConfig.IdxWidth.W))
  val storeRetire     = Input(Bool())
  val hold            = Input(Bool())
  val slowReady       = Input(Bool())
  val loadReady       = Input(Bool())
  val mulReady        = Input(Bool())
  val mulBypass       = Input(Vec(3, Valid(new RegWrite)))
  val issue           = Output(Vec(2, Valid(new IssueToken)))
  val issueSpace      = Output(UInt(2.W))
  val waiting         = Output(Bool())
  val ready           = Output(Bool())
  val executing       = Input(Vec(2, new IssueToken))
  val execBank        = Input(Vec(2, Vec(if (p.ExtF) 3 else 2, Bool())))
  val nextBank        = Output(Vec(2, Vec(if (p.ExtF) 3 else 2, Bool())))
  val active          = Input(Vec(2, Bool()))
  val operands        = Output(Vec(2, new ExecuteEntry))
  val draining        = Output(Bool())
  val csrSource       = Output(UInt(32.W))
  val headPd          = Output(UInt(p.PhysWidth.W))
  val retire          = Output(Vec(2, new RetireEntry))
  val head            = Output(UInt(RobConfig.IdxWidth.W))
  val tail            = Output(UInt(RobConfig.IdxWidth.W))
  val count           = Output(UInt(RobConfig.CountWidth.W))
  val archPc          = Output(UInt(32.W))
  val serializeActive = Output(Bool())
  val intRegs         = Output(Vec(32, UInt(32.W)))
  val fpRegs          = Output(Vec(32, UInt(32.W)))
  val canCommit0      = Output(Bool())
  val canCommit1      = Output(Bool())
  val commitCount     = Output(UInt(2.W))
}

/** The two dispatch slots always occupy consecutive ROB addresses. Splitting
  * even and odd IDs gives each metadata bank a single write port. Read users
  * select only the fields required at their stage. No payload reset or clear.
  */
private class RobTable[T <: Data](
    gen:    T,
    tail:   UInt,
    alloc:  Vec[Valid[DispatchEntry]],
    values: Seq[T],
) {
  val banks = Seq.tabulate(2) { i =>
    val bank   = Mem(RobConfig.Depth / 2, gen.cloneType)
    val second = tail(0) =/= i.U
    when(Mux(second, alloc(1).valid, alloc(0).valid)) {
      bank.write(
        (tail + second)(RobConfig.IdxWidth - 1, 1),
        Mux(second, values(1), values(0)),
      )
    }
    bank
  }
  def read(idx: UInt): T = {
    val row = idx(RobConfig.IdxWidth - 1, 1)
    Mux(idx(0), banks(1).read(row), banks(0).read(row))
  }
}

/** Retirement is driven only by the head pair, the completion bit vector and
  * the oldest outstanding exception. Dispatch is stopped during rollback;
  * execution of survivors and outstanding responses can continue. Undo walks
  * at most two records per cycle from the old tail down to the new tail.
  */
class Rob(implicit p: HamshotParameter) extends Module {
  val io = IO(new RobIO)
  import RobConfig._
  val rename = Module(new Rename)
  val iq     = Module(new IssueQueue)
  val prf    = Module(new PhysicalRegFile)
  prf.io.fwd := io.mulBypass
  val head      = RegInit(0.U(IdxWidth.W))
  val tail      = RegInit(0.U(IdxWidth.W))
  val count     = RegInit(0.U(CountWidth.W))
  val archPc    = RegInit(p.ResetValue.U(32.W))
  val done      = RegInit(0.U(Depth.W))
  val serial    = RegInit(false.B)
  val serialId  = Reg(UInt(IdxWidth.W))
  val serialSrc = Reg(UInt(p.PhysWidth.W))
  val nSrc      = if (p.ExtF) 3 else 2
  val bankQuery = Wire(Vec(2 * nSrc, UInt(p.PhysWidth.W)))
  for (i <- 0 until 2) {
    for (j <- 0 until nSrc) {
      bankQuery(i * nSrc + j) :=
        Mux(io.hold, io.executing(i).src(j), iq.io.issue(i).bits.src(j))
      io.nextBank(i)(j) := prf.io.bankData(i * nSrc + j)
    }
  }
  prf.io.bankQuery    := bankQuery
  prf.io.csrQueryAddr := serialSrc
  val csrBank         = prf.io.csrBank
  val undoTail        = Reg(UInt(IdxWidth.W))
  val undoCount       = RegInit(0.U(CountWidth.W))
  val recovering      = undoCount.orR
  val excBits         = RegInit(VecInit(Seq.fill(Depth)(false.B)))
  val excCause        = RegInit(VecInit(Seq.fill(Depth)(0.U(6.W))))
  val excTval         = RegInit(VecInit(Seq.fill(Depth)(0.U(32.W))))
  val taken           = Reg(UInt(Depth.W))
  val targets         = Mem(Depth, UInt(32.W))
  val flags           = if (p.ExtF) Some(Mem(Depth, UInt(5.W))) else None
  private val payload =
    new RobTable(new DispatchEntry, tail, io.alloc, io.alloc.map(_.bits))
  private val mapping =
    new RobTable(new RenameRecord, tail, io.alloc, rename.io.record.toSeq)
  val branchDist = io.branchFlushIdx - head
  val survivors  = branchDist +& 1.U
  val branchTail = io.branchFlushIdx + 1.U
  val allocCount = io.alloc(0).valid +& io.alloc(1).valid

  rename.io.alloc      := io.alloc
  rename.io.tail       := tail
  rename.io.recovering := recovering
  iq.io.alloc          := io.alloc
  iq.io.token          := rename.io.token
  iq.io.dest           := rename.io.record.map(_.pd)
  iq.io.head           := head
  iq.io.flush.valid    := io.branchFlush
  iq.io.flush.bits     := io.branchFlushIdx
  iq.io.trap           := io.trapValid
  iq.io.hold           := io.hold
  iq.io.slowReady      := io.slowReady
  iq.io.loadReady      := io.loadReady
  iq.io.mulReady       := io.mulReady
  io.issue             := iq.io.issue
  io.issueSpace        := iq.io.space
  io.waiting           := iq.io.waiting
  io.ready             := iq.io.ready
  io.draining          := prf.io.draining
  io.head              := head
  io.tail              := tail
  io.count             := count
  io.archPc            := archPc
  io.serializeActive   := serial || recovering

  // PRF addresses are registered in the execute tokens. CSR is serialized and
  // can reuse port zero after all earlier producers have retired.
  val first   = payload.read(head)
  val csrHead = serial && serialId === head
  val csrPort = if (p.ExtF) 4 else 0
  io.csrSource := prf.io.readData(csrPort)
  io.headPd    := mapping.read(head).pd
  // CSR is serialized at the head, so no younger instruction is active and
  // its source can share the slot-0 read port (or the F-extension src3 port).
  val readBank = Wire(Vec(if (p.ExtF) 5 else 4, Bool()))
  for (i <- 0 until 2) {
    for (j <- 0 until 2) readBank(2 * i + j) := io.execBank(i)(j)
  }
  if (p.ExtF) {
    prf.io.readAddr(4) := Mux(csrHead, serialSrc, io.executing(0).src(2))
    readBank(4)        := Mux(csrHead, csrBank, io.execBank(0)(2))
  } else {
    prf.io.readAddr(0) := Mux(csrHead, serialSrc, io.executing(0).src(0))
    readBank(0)        := Mux(csrHead, csrBank, io.execBank(0)(0))
  }
  prf.io.readBank := readBank
  for (i <- 0 until 2) {
    val token = io.executing(i)
    val data  = payload.read(token.idx)
    val e     = io.operands(i)
    e.waiveAs[DispatchEntry](_.src1Val, _.src2Val, _.src3Val) :<= data
    for (j <- 0 until 2) {
      val port = 2 * i + j
      if (port != csrPort) {
        prf.io.readAddr(port) := token.src(j)
      }
    }
    e.src1Val := prf.io.readData(2 * i)
    e.src2Val := prf.io.readData(2 * i + 1)
    e.src3Val := 0.U
    if (p.ExtF && i == 0) {
      e.src3Val := prf.io.readData(4)
    }
  }

  // Fixed-latency instructions wake from the registered issue token so the
  // wake path never traverses execute/LSU combinational logic. Other completions
  // wake one cycle later (or directly on the shared result port two/three).
  val delayed  = Wire(Vec(2, Valid(UInt(p.PhysWidth.W))))
  val complete = io.comp.zipWithIndex.map { case (c, i) =>
    val pd = c.pd
    val w  = prf.io.write(i)
    w.valid     := c.valid && !c.exc && pd.orR
    w.bits.addr := pd
    w.bits.data := c.result
    if (i < 2) {
      val e     = io.executing(i)
      val early = io.active(i) && !io.hold &&
        !e.load && !e.store && !e.div && !e.fp && e.pd.orR
      iq.io.wake(i).valid := early
      iq.io.wake(i).bits  := e.pd
      delayed(i).valid    := w.valid && !early
      delayed(i).bits     := pd
    } else {
      iq.io.wake(i).valid := w.valid
      iq.io.wake(i).bits  := pd
    }
    Mux(c.valid, UIntToOH(c.idx, Depth), 0.U)
  }.reduce(_ | _)
  val late = Mux(delayed(0).valid, delayed(0), delayed(1))
  iq.io.wake(3).valid := RegNext(late.valid, false.B)
  iq.io.wake(3).bits  := RegNext(late.bits)
  if (p.Sim) assert(!(delayed(0).valid && delayed(1).valid))
  val allocated = io.alloc.zipWithIndex.map { case (a, i) =>
    Mux(a.valid, UIntToOH(tail + i.U, Depth), 0.U)
  }.reduce(_ | _)
  val mulDoneMask =
    Mux(io.mulDone.valid, UIntToOH(io.mulDone.bits, Depth), 0.U)
  done := (done | complete | mulDoneMask) & ~allocated
  // At most one control instruction executes per pair. Untaken instructions
  // (including non-branches) retire at pc+len; no next-PC completion crossbar.
  val jump0 = io.comp(0).valid && io.comp(0).taken
  val jump1 = io.comp(1).valid && io.comp(1).taken
  val jump  = Mux(jump1, io.comp(1), io.comp(0))
  when(jump0 || jump1)(targets.write(jump.idx, jump.nextPc))
  taken :=
    (taken | Mux(jump0 || jump1, UIntToOH(jump.idx, Depth), 0.U)) & ~allocated
  if (p.ExtF)
    when(io.comp(0).valid)(flags.get.write(io.comp(0).idx, io.comp(0).fflags))

  when(io.alloc(0).valid) {
    excBits(tail) := io.alloc(0).bits.exc
    when(io.alloc(0).bits.exc) {
      excCause(tail) := io.alloc(0).bits.cause
      excTval(tail)  := io.alloc(0).bits.tval
    }
  }
  when(io.alloc(1).valid) {
    excBits(tail + 1.U) := io.alloc(1).bits.exc
    when(io.alloc(1).bits.exc) {
      excCause(tail + 1.U) := io.alloc(1).bits.cause
      excTval(tail + 1.U)  := io.alloc(1).bits.tval
    }
  }
  for (c <- io.comp) {
    when(c.valid && c.exc) {
      excBits(c.idx)  := true.B
      excCause(c.idx) := c.cause
      excTval(c.idx)  := c.tval
    }
  }

  for (i <- 0 until 2) {
    val idx  = head + i.U
    val data = if (i == 0) first else payload.read(idx)
    val e    = io.retire(i)
    e.waiveAs[DispatchEntry](_.valid, _.done, _.result, _.taken, _.fflags) :<=
      data
    e.valid  := count > i.U
    e.done   := done(idx)
    e.exc    := excBits(idx)
    e.cause  := excCause(idx)
    e.result := excTval(idx)
    e.taken  := taken(idx)
    e.fflags := (if (p.ExtF) flags.get.read(idx) else 0.U)
    val update = mapping.read(Mux(recovering, undoTail - (i + 1).U, idx))
    rename.io.undo(i).valid   := undoCount > i.U
    rename.io.undo(i).bits    := update
    rename.io.retire(i).valid := (if (i == 0) io.canCommit0 else io.canCommit1)
    rename.io.retire(i).bits  := update
  }
  val Seq(h, h1) = io.retire.toSeq
  io.canCommit0 := h.valid && h.done && !h.exc && !io.trapValid &&
    !io.branchFlush && (!recovering || io.storeRetire) &&
    (h.info.opClass =/= OpClass.store || io.storeRetire)
  io.canCommit1 := io.canCommit0 && !recovering && h1.valid && h1.done &&
    !h1.exc && h1.info.opClass =/= OpClass.store
  io.commitCount := io.canCommit0 +& io.canCommit1

  def nextPc(e: RetireEntry, id: UInt) =
    Mux(e.taken, targets.read(id), e.pc + e.len)
  when(io.canCommit0) {
    head   := head + io.commitCount
    archPc := Mux(io.canCommit1, nextPc(h1, head + 1.U), nextPc(h, head))
  }
  count := count + allocCount - io.commitCount
  tail  := tail + allocCount
  when(io.alloc(0).valid && io.firstSerial) {
    serial    := true.B
    serialId  := tail
    serialSrc := rename.io.token(0).src(0)
  }.elsewhen((io.canCommit0 && head === serialId) ||
    (io.canCommit1 && head + 1.U === serialId)) {
    serial := false.B
  }
  when(recovering) {
    val step = Mux(undoCount > 1.U, 2.U, 1.U)
    undoCount := undoCount - step
    undoTail  := undoTail - step
  }
  when(io.trapValid || io.branchFlush) {
    // A second older redirect during rollback extends the active undo range.
    val remaining =
      Mux(recovering, undoCount - Mux(undoCount > 1.U, 2.U, 1.U), 0.U)
    when(!recovering)(undoTail := tail)
    undoCount := remaining + count - Mux(io.trapValid, 0.U, survivors)
    tail      := Mux(io.trapValid, head, branchTail)
    count     := Mux(io.trapValid, 0.U, survivors)
    when(io.trapValid)(archPc  := io.trapPc)
    when(io.trapValid || (serialId - head) > branchDist)(serial := false.B)
  }
  io.intRegs := 0.U.asTypeOf(io.intRegs)
  io.fpRegs  := 0.U.asTypeOf(io.fpRegs)
  if (p.Sim) {
    // Simulation shadow only: architectural state changes on retirement, never
    // on a speculative write, and is not a read port of the synthesized PRF.
    val results = Reg(Vec(Depth, UInt(32.W)))
    for (c <- io.comp) when(c.valid)(results(c.idx) := c.result)
    val regs = RegInit(VecInit(Seq.fill(32)(0.U(32.W))))
    val fp   = RegInit(VecInit(Seq.fill(32)(0.U(32.W))))
    for (i <- 0 until 2) {
      val e          = io.retire(i)
      val retireIdx  = head + i.U
      val compResult = WireDefault(results(retireIdx))
      for (c <- io.comp) {
        when(c.valid && c.idx === retireIdx)(compResult := c.result)
      }
      val value = Mux(e.exc, results(retireIdx), compResult)
      when(!e.exc)(e.result := value)
      when(rename.io.retire(i).valid) {
        when(e.info.writeRd && e.info.rd.orR)(regs(e.info.rd) := value)
        when(e.info.writeFpRd)(fp(e.info.rd)                  := value)
      }
    }
    io.intRegs := regs
    io.fpRegs  := fp
    assert(count +& undoCount <= Depth.U)
    assert(!io.storeRetire || io.canCommit0)
  }
}
