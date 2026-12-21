package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.BranchFlushPayload
import hamshot.core.PcRedirect
import hamshot.isa.OpClass

class RobIO(implicit p: HamshotParameters[_]) extends Bundle {
  val alloc           = Input(Vec(2, Valid(new DispatchEntry)))
  val firstSerial     = Input(Bool())
  val comp            = Input(Vec(4, new Completion))
  val trapRedirect    = Input(Valid(new PcRedirect))
  val branchFlush     = Input(Valid(new BranchFlushPayload))
  val storeRetire     = Input(Bool())
  val hold            = Input(Bool())
  val mulBypass       = Input(Vec(2, Valid(new RegWrite)))
  val mulWake         = Input(Valid(UInt(p.PhysWidth.W)))
  val directWake      = Input(Valid(UInt(p.PhysWidth.W)))
  val wakeComp2       = Input(Valid(UInt(p.PhysWidth.W)))
  val wakeSerial      = Input(Valid(UInt(p.PhysWidth.W)))
  val issue           = Output(Vec(2, Valid(new IssueToken)))
  val issueSpace      = Output(UInt(2.W))
  val waiting         = Output(Bool())
  val ready           = Output(Bool())
  val executing       = Input(Vec(2, new IssueToken))
  val active          = Input(Vec(2, Bool()))
  val operands        = Output(Vec(2, new ExecuteEntry))
  val draining        = Output(Bool())
  val csrSource       = Output(UInt(32.W))
  val serialReadSel2  = Input(Bool())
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

class RobException extends Bundle {
  val cause = UInt(6.W)
  val tval  = UInt(32.W)
}

/** Retirement is driven only by the head pair, the completion bit vector and
  * the oldest outstanding exception. Dispatch is stopped during rollback;
  * execution of survivors and outstanding responses can continue. Undo walks
  * at most two records per cycle from the old tail down to the new tail.
  */
class Rob(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new RobIO)
  import RobConfig._

  // Submodules & State

  val rename = Module(new Rename)
  val iq     = Module(new IssueQueue)
  val prf    = Module(new PhysicalRegFile)
  prf.io.fwd := io.mulBypass
  val head       = RegInit(0.U(IdxWidth.W))
  val tail       = RegInit(0.U(IdxWidth.W))
  val count      = RegInit(0.U(CountWidth.W))
  val archPc     = RegInit(p.ResetValue.U(32.W))
  val done       = RegInit(0.U(Depth.W))
  val serial     = RegInit(false.B)
  val serialId   = Reg(UInt(IdxWidth.W))
  val serialSrc  = Reg(UInt(p.PhysWidth.W))
  val serialSrc2 = RegInit(0.U(p.PhysWidth.W))
  val undoTail   = Reg(UInt(IdxWidth.W))
  val undoCount  = RegInit(0.U(CountWidth.W))
  val recovering = undoCount.orR

  // Exception Storage

  // Exception metadata is split by producer so each source owns one write
  // port and the cause/tval payload stays in distributed RAM. The tag table
  // records which source (if any) holds the exception for each ROB entry.
  val excSrcNone      = 0.U(2.W)
  val excSrcDispatch  = 1.U(2.W)
  val excSrcComp2     = 2.U(2.W)
  val excSrcComp3     = 3.U(2.W)
  val excTag          = RegInit(VecInit(Seq.fill(Depth)(0.U(2.W))))
  val excDispatch     = Mem(Depth, new RobException)
  val excComp2        = Mem(Depth, new RobException)
  val excComp3        = Mem(Depth, new RobException)
  val taken           = Reg(UInt(Depth.W))
  val patched         = RegInit(0.U(Depth.W))
  val targets         = Mem(Depth, UInt(32.W))
  val flags           = if (p.ExtF) Some(Mem(Depth, UInt(5.W))) else None
  private val payload =
    new RobTable(new DispatchEntry, tail, io.alloc, io.alloc.map(_.bits))
  private val mapping =
    new RobTable(new RenameRecord, tail, io.alloc, rename.io.record.toSeq)

  // Branch Flush Survivors

  val branchDist = io.branchFlush.bits.idx - head
  val survivors  = branchDist +& 1.U
  val branchTail = io.branchFlush.bits.idx + 1.U
  val allocCount = io.alloc(0).valid +& io.alloc(1).valid

  // Submodule Wiring

  rename.io.alloc      := io.alloc
  rename.io.tail       := tail
  rename.io.recovering := recovering
  rename.io.trapValid  := io.trapRedirect.valid
  iq.io.alloc          := io.alloc
  iq.io.token          := rename.io.token
  iq.io.waitSrc        := rename.io.waitSrc
  iq.io.rawDep         := rename.io.rawDep
  iq.io.dest           := rename.io.record.map(_.pd)
  iq.io.head           := head
  iq.io.flush.valid    := io.branchFlush.valid
  iq.io.flush.bits     := io.branchFlush.bits.idx
  iq.io.trap           := io.trapRedirect.valid
  iq.io.hold           := io.hold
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

  // Operand Read

  // PRF addresses are registered in the execute tokens. CSR is serialized and
  // has a dedicated read port.
  val first          = payload.read(head)
  val csrHead        = serial && serialId === head
  val serialReadAddr =
    Mux(io.serialReadSel2, serialSrc2, serialSrc)
  prf.io.readAddr(if (p.ExtF) 5 else 4) := serialReadAddr
  io.csrSource                          := prf.io.readData(if (p.ExtF) 5 else 4)
  io.headPd                             := mapping.read(head).pd
  for (i <- 0 until 2) {
    val token = io.executing(i)
    val data  = payload.read(token.idx)
    val e     = io.operands(i)
    e.waiveAs[DispatchEntry](_.src1Val, _.src2Val, _.src3Val) :<= data
    for (j <- 0 until 2) {
      val port = 2 * i + j
      prf.io.readAddr(port) := token.src(j)
    }
    e.src1Val := prf.io.readData(2 * i)
    e.src2Val := prf.io.readData(2 * i + 1)
    e.src3Val := 0.U
    if (p.ExtF && i == 0) {
      prf.io.readAddr(4) := token.src(2)
      e.src3Val          := prf.io.readData(4)
    }
  }

  // Completions & Wakeup

  // Fixed-latency instructions wake from the registered issue token; other
  // completions (CSR, DIV/FP, LSU and multiply results) wake from their
  // already-registered completion record.
  val complete = io.comp.zipWithIndex.map { case (c, i) =>
    val pd = c.pd
    val w  = prf.io.write(i)
    w.valid     := c.valid && !c.exc && pd.orR
    w.bits.addr := pd
    w.bits.data := c.result
    if (i < 2) {
      val e     = io.executing(i)
      val early = io.active(i) &&
        !e.load && !e.store && !e.mul && !e.div && !e.fp && e.pd.orR
      iq.io.wake(i).valid := early
      iq.io.wake(i).bits  := e.pd
    } else if (i == 2) {
      // CSR/system/atomic completions are serialized and have no younger
      // waiters in the IQ. Drive the wake port only from non-serial completion
      // sources (loads and multiplies) to keep the head/CSR cone off issue.
      iq.io.wake(i).valid := io.wakeComp2.valid
      iq.io.wake(i).bits  := io.wakeComp2.bits
    } else {
      iq.io.wake(i).valid := w.valid
      iq.io.wake(i).bits  := pd
    }
    Mux(c.valid, UIntToOH(c.idx, Depth), 0.U)
  }.reduce(_ | _)
  iq.io.wake(4).valid := io.mulWake.valid && io.mulWake.bits.orR
  iq.io.wake(4).bits  := io.mulWake.bits
  iq.io.wake(5).valid := io.directWake.valid && io.directWake.bits.orR
  iq.io.wake(5).bits  := io.directWake.bits
  iq.io.wakeSerial    := io.wakeSerial

  // Allocation

  val allocated = io.alloc.zipWithIndex.map { case (a, i) =>
    Mux(a.valid, UIntToOH(tail + i.U, Depth), 0.U)
  }.reduce(_ | _)
  done := (done | complete) & ~allocated

  // Branch Targets

  // Predicted control completions carry the predicted next-PC in the payload
  // target, so they only update the direction bit. Direct completions (mret)
  // and mispredict patches write the target table and set the patched bit.
  val jump0      = io.comp(0).valid && io.comp(0).taken
  val jump1      = io.comp(1).valid && io.comp(1).taken
  val jump       = Mux(jump1, io.comp(1), io.comp(0))
  val jumpV      = jump0 || jump1
  val jumpDirect = jumpV && !jump.predTarget
  // Merge the two mutually-exclusive target sources into one write port so
  // the target table stays a distributed RAM instead of dissolving into FFs.
  val targetWriteEn  = io.branchFlush.valid || jumpDirect
  val targetWriteIdx =
    Mux(io.branchFlush.valid, io.branchFlush.bits.idx, jump.idx)
  val targetWriteData =
    Mux(io.branchFlush.valid, io.branchFlush.bits.target, jump.nextPc)
  when(targetWriteEn) {
    targets.write(targetWriteIdx, targetWriteData)
  }
  val jumpMask =
    Mux(jumpV, UIntToOH(jump.idx, Depth), 0.U(Depth.W))
  val directMask =
    Mux(jumpDirect, UIntToOH(jump.idx, Depth), 0.U(Depth.W))
  val flushOH =
    Mux(
      io.branchFlush.valid,
      UIntToOH(io.branchFlush.bits.idx, Depth),
      0.U(Depth.W),
    )
  val flushSet =
    Mux(
      io.branchFlush.valid && io.branchFlush.bits.taken,
      flushOH,
      0.U(Depth.W),
    )
  val flushClr =
    Mux(
      io.branchFlush.valid && !io.branchFlush.bits.taken,
      flushOH,
      0.U(Depth.W),
    )
  taken   := ((taken | jumpMask | flushSet) & ~allocated) & ~flushClr
  patched := (patched | directMask | flushOH) & ~allocated
  if (p.ExtF)
    when(io.comp(0).valid)(flags.get.write(io.comp(0).idx, io.comp(0).fflags))

  // Exception Recording

  def exceptionInfo(cause: UInt, tval: UInt): RobException = {
    val info = Wire(new RobException)
    info.cause := cause
    info.tval  := tval
    info
  }
  val alloc0Exc = io.alloc(0).valid && io.alloc(0).bits.exc
  val comp2Exc  = io.comp(2).valid && io.comp(2).exc
  val comp3Exc  = io.comp(3).valid && io.comp(3).exc
  if (p.Sim) {
    // Frontend serializes dispatch-time exceptions into slot 0, and the core
    // only produces execution exceptions on completion ports 2 and 3.
    assert(!(io.alloc(1).valid && io.alloc(1).bits.exc))
    assert(!(io.comp(0).valid && io.comp(0).exc))
    assert(!(io.comp(1).valid && io.comp(1).exc))
  }
  when(alloc0Exc) {
    excDispatch.write(
      tail,
      exceptionInfo(io.alloc(0).bits.cause, io.alloc(0).bits.tval),
    )
  }
  when(comp2Exc) {
    excComp2.write(
      io.comp(2).idx,
      exceptionInfo(io.comp(2).cause, io.comp(2).tval),
    )
  }
  when(comp3Exc) {
    excComp3.write(
      io.comp(3).idx,
      exceptionInfo(io.comp(3).cause, io.comp(3).tval),
    )
  }
  when(io.alloc(0).valid) {
    excTag(tail) := Mux(io.alloc(0).bits.exc, excSrcDispatch, excSrcNone)
  }
  when(io.alloc(1).valid) {
    excTag(tail + 1.U) := excSrcNone
  }
  when(comp2Exc) {
    excTag(io.comp(2).idx) := excSrcComp2
  }
  when(comp3Exc) {
    excTag(io.comp(3).idx) := excSrcComp3
  }

  // Retirement & Undo

  for (i <- 0 until 2) {
    val idx          = head + i.U
    val data         = if (i == 0) first else payload.read(idx)
    val e            = io.retire(i)
    val tag          = excTag(idx)
    val dispatchInfo = excDispatch(idx)
    val comp2Info    = excComp2(idx)
    val comp3Info    = excComp3(idx)
    val info         = WireDefault(0.U.asTypeOf(new RobException))
    switch(tag) {
      is(excSrcDispatch)(info := dispatchInfo)
      is(excSrcComp2)(info    := comp2Info)
      is(excSrcComp3)(info    := comp3Info)
    }
    e.waiveAs[DispatchEntry](_.valid, _.done, _.result, _.taken, _.fflags) :<=
      data
    e.valid  := count > i.U
    e.done   := done(idx)
    e.exc    := tag =/= excSrcNone
    e.cause  := info.cause
    e.result := info.tval
    e.taken  := taken(idx)
    e.fflags := (if (p.ExtF) flags.get.read(idx) else 0.U)
    val update = mapping.read(idx)
    rename.io.retire(i).valid := (if (i == 0) io.canCommit0 else io.canCommit1)
    rename.io.retire(i).bits  := update
  }
  for (i <- 0 until 4) {
    rename.io.undo(i).valid := undoCount > i.U
    rename.io.undo(i).bits  := mapping.read(undoTail - (i + 1).U)
  }
  val Seq(h, h1) = io.retire.toSeq

  // Commit Control

  io.canCommit0 := h.valid && h.done && !h.exc && !io.trapRedirect.valid &&
    !io.branchFlush.valid && (!recovering || io.storeRetire) &&
    (h.info.opClass =/= OpClass.store || io.storeRetire)
  io.canCommit1 := io.canCommit0 && !recovering && h1.valid && h1.done &&
    !h1.exc && h1.info.opClass =/= OpClass.store
  io.commitCount := io.canCommit0 +& io.canCommit1

  // Head/Tail Update

  def nextPc(e: RetireEntry, id: UInt) =
    Mux(
      e.taken,
      Mux(patched(id), targets.read(id), e.targetAddr),
      e.pc + e.len,
    )
  when(io.canCommit0) {
    head   := head + io.commitCount
    archPc := Mux(io.canCommit1, nextPc(h1, head + 1.U), nextPc(h, head))
  }
  count := count + allocCount - io.commitCount
  tail  := tail + allocCount
  when(io.alloc(0).valid && io.firstSerial) {
    serial     := true.B
    serialId   := tail
    serialSrc  := rename.io.token(0).src(0)
    serialSrc2 := rename.io.token(0).src(1)
  }.elsewhen((io.canCommit0 && head === serialId) ||
    (io.canCommit1 && head + 1.U === serialId)) {
    serial := false.B
  }

  // Rollback

  val undoStep = Mux(undoCount > 4.U, 4.U, undoCount)
  when(recovering) {
    undoCount := undoCount - undoStep
    undoTail  := undoTail - undoStep
  }
  when(io.trapRedirect.valid || io.branchFlush.valid) {
    // A second older redirect during rollback extends the active undo range.
    val remaining         = Mux(recovering, undoCount - undoStep, 0.U)
    when(!recovering)(undoTail         := tail)
    undoCount := remaining + count - Mux(io.trapRedirect.valid, 0.U, survivors)
    tail := Mux(io.trapRedirect.valid, head, branchTail)
    count := Mux(io.trapRedirect.valid, 0.U, survivors)
    when(io.trapRedirect.valid)(archPc := io.trapRedirect.bits.pc)
    when(io.trapRedirect.valid || (serialId - head) > branchDist)(serial :=
      false.B)
  }

  // Simulation Shadow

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
      val e     = io.retire(i)
      val value = results(head + i.U)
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
