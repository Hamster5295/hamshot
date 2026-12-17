package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.OpClass

class RobIO(implicit p: HamshotParameter) extends Bundle {
  val alloc           = Input(Vec(2, Valid(new DispatchEntry)))
  val firstSerial     = Input(Bool())
  val comp            = Input(Vec(3, new Completion))
  val lsuComp         = Input(new Completion)
  val trapValid       = Input(Bool())
  val trapPc          = Input(UInt(32.W))
  val branchFlush     = Input(Bool())
  val branchFlushIdx  = Input(UInt(RobConfig.IdxWidth.W))
  val branchFlushSeq  = Input(UInt((RobConfig.IdxWidth + 1).W))
  val storeRetire     = Input(Bool())
  val hold            = Input(Bool())
  val slowReady       = Input(Bool())
  val loadReady       = Input(Bool())
  val issue           = Output(Vec(2, Valid(new IssueToken)))
  val issueSpace      = Output(UInt(2.W))
  val waiting         = Output(Bool())
  val ready           = Output(Bool())
  val executing       = Input(Vec(2, new IssueToken))
  val active          = Input(Vec(2, Bool()))
  val wbBypass        = Input(Vec(3, Valid(new RegWrite)))
  val executeBypass   = Input(Vec(2, Valid(new RegWrite)))
  val operands        = Output(Vec(2, new ExecuteEntry))
  val csrSource       = Output(UInt(32.W))
  val serialPd        = Output(UInt(p.PhysWidth.W))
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
  val rename          = Module(new Rename)
  val iq              = Module(new IssueQueue)
  val prf             = Module(new PhysicalRegFile)
  val head            = RegInit(0.U(IdxWidth.W))
  val tail            = RegInit(0.U(IdxWidth.W))
  val tailSeq         = RegInit(0.U((IdxWidth + 1).W))
  val count           = RegInit(0.U(CountWidth.W))
  val archPc          = RegInit(p.ResetValue.U(32.W))
  val done            = RegInit(0.U(Depth.W))
  val serial          = RegInit(false.B)
  val serialId        = Reg(UInt(IdxWidth.W))
  val serialSrc       = Reg(UInt(p.PhysWidth.W))
  val serialPd        = Reg(UInt(p.PhysWidth.W))
  val undoTail        = Reg(UInt(IdxWidth.W))
  val undoCount       = RegInit(0.U(CountWidth.W))
  val recovering      = undoCount.orR
  val fault           = RegInit(false.B)
  val faultId         = Reg(UInt(IdxWidth.W))
  val cause           = Reg(UInt(6.W))
  val tval            = Reg(UInt(32.W))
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
  rename.io.tailSeq    := tailSeq
  rename.io.recovering := recovering
  iq.io.reclaim        := rename.io.reclaim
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
  io.issue             := iq.io.issue
  io.issueSpace        := iq.io.space
  io.waiting           := iq.io.waiting
  io.ready             := iq.io.ready
  io.head              := head
  io.tail              := tail
  io.count             := count
  io.archPc            := archPc
  io.serializeActive   := serial || recovering
  io.serialPd          := serialPd

  // PRF addresses are registered in the execute tokens. CSR is serialized and
  // can reuse port zero after all earlier producers have retired.
  val first   = payload.read(head)
  val csrPort = prf.io.readAddr.size - 1
  prf.io.readAddr(csrPort) := serialSrc
  io.csrSource             := prf.io.readData(csrPort)
  for (i <- 0 until 2) {
    val token = io.executing(i)
    val data  = payload.read(token.idx)
    val e     = io.operands(i)
    e.waiveAs[DispatchEntry](_.src1Val, _.src2Val, _.src3Val) :<= data
    for (j <- 0 until 2) {
      val port = 2 * i + j
      prf.io.readAddr(port) := token.src(j)
    }
    def bypassed(src: UInt, data: UInt): UInt = {
      val hitE0 = io.executeBypass(0).valid &&
        io.executeBypass(0).bits.addr === src
      val hitE1 = io.executeBypass(1).valid &&
        io.executeBypass(1).bits.addr === src
      val hitW0 = io.wbBypass(0).valid && io.wbBypass(0).bits.addr === src
      val hitW1 = io.wbBypass(1).valid && io.wbBypass(1).bits.addr === src
      val hitL  = io.wbBypass(2).valid && io.wbBypass(2).bits.addr === src
      Mux(
        hitE0,
        io.executeBypass(0).bits.data,
        Mux(
          hitE1,
          io.executeBypass(1).bits.data,
          Mux(
            hitL,
            io.wbBypass(2).bits.data,
            Mux(
              hitW0,
              io.wbBypass(0).bits.data,
              Mux(hitW1, io.wbBypass(1).bits.data, data),
            ),
          ),
        ),
      )
    }
    e.src1Val := bypassed(token.src(0), prf.io.readData(2 * i))
    e.src2Val := bypassed(token.src(1), prf.io.readData(2 * i + 1))
    e.src3Val := 0.U
    if (p.ExtF && i == 0) {
      prf.io.readAddr(4) := token.src(2)
      e.src3Val          := bypassed(token.src(2), prf.io.readData(4))
    }
  }

  // Wakeup uses only registered instruction tags. Fixed-latency instructions
  // wake their consumers while leaving RR; all WB completions also publish
  // their destination tag. The latter covers loads, divides and trapping
  // instructions without placing ALU/SQ data on the select path.
  // Serial CSR/system completions are delivered on the comp port one cycle
  // before any consumer can exist; register their wakeup so the comp mux is
  // off the IQ wakeup/select path.
  val ext0WakeValid = RegInit(false.B)
  val ext0WakePd    = Reg(UInt(p.PhysWidth.W))
  val comp0Write    = io.comp(0).valid && !io.comp(0).exc && io.comp(0).pd.orR
  val ext0WakeNow   = comp0Write && !io.wbBypass(0).valid
  ext0WakeValid := ext0WakeNow
  when(ext0WakeNow)(ext0WakePd := io.comp(0).pd)
  val complete = io.comp.zipWithIndex.map { case (c, i) =>
    val pd = c.pd
    val w  = prf.io.write(i)
    w.valid     := c.valid && !c.exc && pd.orR
    w.bits.addr := pd
    w.bits.data := c.result
    if (i < 2) {
      val fast = io.active(i) && !io.hold && io.executing(i).fixed &&
        io.executing(i).pd.orR
      iq.io.wake(i).valid := fast
      iq.io.wake(i).bits  := io.executing(i).pd
      // Wake from the execute writeback token rather than the top-level comp
      // bus so serial CSR/system completions do not sit on the wakeup path.
      if (i == 0) {
        iq.io.wake(2).valid := io.wbBypass(0).valid || ext0WakeValid
        iq.io.wake(2).bits  := Mux(
          io.wbBypass(0).valid,
          io.wbBypass(0).bits.addr,
          ext0WakePd,
        )
      } else {
        iq.io.wake(i + 2).valid := io.wbBypass(i).valid
        iq.io.wake(i + 2).bits  := io.wbBypass(i).bits.addr
      }
    } else {
      // Wake on the raw load response, one cycle before its registered WB
      // completion. The dependent instruction reads the result through the
      // load writeback bypass when it reaches RR.
      val rawLoadWake = io.lsuComp.valid && !io.lsuComp.exc &&
        io.lsuComp.pd.orR
      iq.io.wake(4).valid := rawLoadWake || io.wbBypass(2).valid
      iq.io.wake(4).bits  :=
        Mux(rawLoadWake, io.lsuComp.pd, io.wbBypass(2).bits.addr)
    }
    Mux(c.valid, UIntToOH(c.idx, Depth), 0.U)
  }.reduce(_ | _)
  val allocated = io.alloc.zipWithIndex.map { case (a, i) =>
    Mux(a.valid, UIntToOH(tail + i.U, Depth), 0.U)
  }.reduce(_ | _)
  done := (done | complete) & ~allocated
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

  // A younger fault cannot retire before the oldest fault, and any redirect
  // killing the oldest also kills all younger faults.
  val faults = io.comp.map(c => (c.valid && c.exc, c.idx, c.cause, c.tval)) :+
    ((
      io.alloc(0).valid && io.alloc(0).bits.exc,
      tail,
      io.alloc(0).bits.cause,
      io.alloc(0).bits.tval,
    ))
  val oldest =
    faults.foldLeft((fault: Bool, faultId: UInt, cause: UInt, tval: UInt)) {
      case ((v, id, why, value), (hit, idx, reason, bad)) =>
        val replace = hit && (!v || (idx - head) < (id - head))
        (
          v || hit,
          Mux(replace, idx, id),
          Mux(replace, reason, why),
          Mux(replace, bad, value),
        )
    }
  fault := oldest._1 && !io.trapValid &&
    (!io.branchFlush || (oldest._2 - head) <= branchDist)
  faultId := oldest._2
  cause   := oldest._3
  tval    := oldest._4

  for (i <- 0 until 2) {
    val idx  = head + i.U
    val data = if (i == 0) first else payload.read(idx)
    val e    = io.retire(i)
    e.waiveAs[DispatchEntry](_.valid, _.done, _.result, _.taken, _.fflags) :<=
      data
    e.valid  := count > i.U
    e.done   := done(idx)
    e.exc    := fault && faultId === idx
    e.cause  := cause
    e.result := tval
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
  count   := count + allocCount - io.commitCount
  tail    := tail + allocCount
  tailSeq := tailSeq + allocCount
  when(io.alloc(0).valid && io.firstSerial) {
    serial    := true.B
    serialId  := tail
    serialSrc := rename.io.token(0).src(0)
    serialPd  := rename.io.token(0).pd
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
    tailSeq   := Mux(
      io.trapValid,
      Cat(0.U(1.W), head),
      io.branchFlushSeq + 1.U,
    )
    count                                   := Mux(io.trapValid, 0.U, survivors)
    when(io.trapValid)(archPc                                   := io.trapPc)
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
