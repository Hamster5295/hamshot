package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.exu.FpRegFile
import hamshot.isa.DecodeInfo
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.utils.CoreUtils.wrapAdd

class RobIO(implicit p: HamshotParameter) extends Bundle {
  // Allocation from the frontend.
  val disp1       = Input(Bool())
  val disp2       = Input(Bool())
  val firstSerial = Input(Bool())
  val allocEntry0 = Input(new AllocEntry)
  val allocEntry1 = Input(new AllocEntry)

  // Completion and issue-start updates from the execution/load-store units.
  val compPorts     = if (p.ExtF) 5 else 4
  val comp          = Input(Vec(compPorts, new Completion))
  val claimMask     = Input(UInt(RobConfig.Depth.W))
  val startValid    = Input(Bool())
  val startIdx      = Input(UInt(RobConfig.IdxWidth.W))
  val startValidExu = Input(Bool())
  val startIdxExu   = Input(UInt(RobConfig.IdxWidth.W))

  // Commit, trap and flush controls.
  val trapValid      = Input(Bool())
  val trapPc         = Input(UInt(32.W))
  val branchFlush    = Input(Bool())
  val branchFlushIdx = Input(UInt(RobConfig.IdxWidth.W))
  val storeRetire    = Input(Bool())
  val storeRetireIdx = Input(UInt(RobConfig.IdxWidth.W))
  val mretPc         = Input(UInt(32.W))

  // Register-file read ports for issue/head operand reads.
  val intReadAddr = Input(Vec(4, UInt(5.W)))
  val intReadHold = Input(Bool())
  val fpReadAddr  = Input(Vec(6, UInt(5.W)))
  val intReadData = Output(Vec(4, UInt(32.W)))
  val fpReadData  = Output(Vec(6, UInt(32.W)))

  // Per-id value-file reads for issue operands.
  val valReadPorts = if (p.ExtF) 10 else 4
  val valReadAddr  = Input(Vec(valReadPorts, UInt(RobConfig.IdxWidth.W)))
  val valReadData  = Output(Vec(valReadPorts, UInt(32.W)))

  // Indexed payload reads for the execution stage.
  val metaReadIdx = Input(Vec(2, UInt(RobConfig.IdxWidth.W)))
  val execMeta    = Output(Vec(2, new DecodeEntry))
  val branchMeta  = Output(Vec(2, new BranchMetaEntry))
  val issueView   = Output(Vec(RobConfig.Depth, new IssueEntry))

  // Views for frontend dispatch and commit/control.
  val ratView           = Output(Vec(32, new RatEntry))
  val fratView          = Output(Vec(32, new RatEntry))
  val doneView          = Output(Vec(RobConfig.Depth, Bool()))
  val headStore         = Output(new HeadStoreView)
  val storeView         = Output(Vec(RobConfig.Depth, new StoreViewEntry))
  val head              = Output(UInt(RobConfig.IdxWidth.W))
  val headGeMask        = Output(UInt(RobConfig.Depth.W))
  val pendingCtrlMask   = Output(UInt(RobConfig.Depth.W))
  val pendingStoreMask  = Output(UInt(RobConfig.Depth.W))
  val pendingSerialMask = Output(UInt(RobConfig.Depth.W))
  val tail              = Output(UInt(RobConfig.IdxWidth.W))
  val count             = Output(UInt(RobConfig.CountWidth.W))
  val archPc            = Output(UInt(32.W))
  val serializeActive   = Output(Bool())
  val serialAtHead      = Output(Bool())
  val headEntry         = Output(new CommitEntry)
  val head1Entry        = Output(new CommitEntry)
  val storeEntry        = Output(new CommitEntry)
  val headSrc1Val       = Output(UInt(32.W))
  val intRegs           = Output(Vec(32, UInt(32.W)))
  val fpRegs            = Output(Vec(32, UInt(32.W)))

  val canCommit0  = Output(Bool())
  val canCommit1  = Output(Bool())
  val commitCount = Output(UInt(2.W))
}

/**
  * Reorder buffer split into indexed tables: hot lifecycle/scoreboard bits,
  * cold decode metadata, branch metadata, completed values, and architectural
  * rename/register state. All consumers access entries by ROB id through narrow
  * ports instead of receiving a full ROB-entry array.
  */
class Rob(implicit p: HamshotParameter) extends Module {
  val io = IO(new RobIO)

  val robDepth = RobConfig.Depth

  val pendingCtrl   = RegInit(0.U(RobConfig.Depth.W))
  val pendingStore  = RegInit(0.U(RobConfig.Depth.W))
  val pendingSerial = RegInit(0.U(RobConfig.Depth.W))
  val issue = RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new IssueEntry))))
  val decodeTbl =
    RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new DecodeEntry))))
  val branchTbl =
    RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new BranchMetaEntry))))
  val valueTbl =
    RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new ValueEntry))))

  val rat  = RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  val frat =
    if (p.ExtF) RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
    else WireDefault(0.U.asTypeOf(Vec(32, new RatEntry)))

  val regFile   = Module(new RegFile)
  val fpRegFile = if (p.ExtF) Some(Module(new FpRegFile)) else None

  val head       = RegInit(0.U(RobConfig.IdxWidth.W))
  val headGeMask = RegInit("hffff".U(RobConfig.Depth.W))
  val tail       = RegInit(0.U(RobConfig.IdxWidth.W))
  val count      = RegInit(0.U(RobConfig.CountWidth.W))
  val archPc     = RegInit(p.ResetValue.U(32.W))

  val serializeActive = RegInit(false.B)
  val serializeId     = RegInit(0.U(RobConfig.IdxWidth.W))

  val headNext = (head + 1.U)(RobConfig.IdxWidth - 1, 0)
  val tailNext = (tail + 1.U)(RobConfig.IdxWidth - 1, 0)

  val metaAddrQ = RegInit(VecInit(Seq.fill(2)(0.U(RobConfig.IdxWidth.W))))
  metaAddrQ := io.metaReadIdx
  for (i <- 0 until 2) {
    io.execMeta(i)   := decodeTbl(metaAddrQ(i))
    io.branchMeta(i) := branchTbl(metaAddrQ(i))
  }

  def mux4x(d: Seq[UInt], sel: UInt): UInt = {
    val lo = Mux(sel(0), d(1), d(0))
    val hi = Mux(sel(0), d(3), d(2))
    Mux(sel(1), hi, lo)
  }

  def readValueWord(addr: UInt): UInt = {
    val entries = (0 until robDepth).map(i => valueTbl(i).result)
    val groups  = (0 until 4).map(k =>
      mux4x(entries.slice(4 * k, 4 * k + 4), addr(1, 0)),
    )
    mux4x(groups, addr(3, 2))
  }

  for (i <- 0 until io.valReadPorts) {
    io.valReadData(i) := readValueWord(io.valReadAddr(i))
  }

  io.issueView := issue
  for (i <- 0 until robDepth) {
    io.doneView(i) := issue(i).done
  }

  def makeCommit(idx: UInt): CommitEntry = {
    val out = WireDefault(0.U.asTypeOf(new CommitEntry))
    val ie  = issue(idx)
    val de  = decodeTbl(idx)
    val be  = branchTbl(idx)
    val ve  = valueTbl(idx)
    out.valid        := ie.valid
    out.done         := ie.done
    out.exc          := ie.exc
    out.cause        := ie.cause
    out.taken        := ie.taken
    out.stStrb       := ie.stStrb
    out.pc           := de.pc
    out.inst         := de.inst
    out.len          := de.len
    out.info         := de.info
    out.result       := ve.result
    out.compTarget   := ve.target
    out.initTarget   := be.predTarget
    out.fflags       := ve.fflags
    out.predBhtIndex := be.predBhtIndex
    out.src1Ready    := ie.src1Ready
    out.src2Ready    := ie.src2Ready
    out.fpSrc1Ready  := ie.fpSrc1Ready
    out.fpSrc2Ready  := ie.fpSrc2Ready
    out.fpSrc3Ready  := ie.fpSrc3Ready
    out
  }

  val headIssue  = issue(head)
  val headDecode = decodeTbl(head)
  val headBranch = branchTbl(head)
  val headValue  = valueTbl(head)
  val headEntry  = WireDefault(0.U.asTypeOf(new CommitEntry))
  val eHead1     = makeCommit(headNext)
  headEntry.valid        := headIssue.valid
  headEntry.done         := headIssue.done
  headEntry.exc          := headIssue.exc
  headEntry.cause        := headIssue.cause
  headEntry.taken        := headIssue.taken
  headEntry.stStrb       := headIssue.stStrb
  headEntry.pc           := headDecode.pc
  headEntry.inst         := headDecode.inst
  headEntry.len          := headDecode.len
  headEntry.info         := headDecode.info
  headEntry.result       := headValue.result
  headEntry.compTarget   := headValue.target
  headEntry.initTarget   := headBranch.predTarget
  headEntry.fflags       := headValue.fflags
  headEntry.predBhtIndex := headBranch.predBhtIndex
  headEntry.src1Ready    := headIssue.src1Ready
  headEntry.src2Ready    := headIssue.src2Ready
  headEntry.fpSrc1Ready  := headIssue.fpSrc1Ready
  headEntry.fpSrc2Ready  := headIssue.fpSrc2Ready
  headEntry.fpSrc3Ready  := headIssue.fpSrc3Ready
  io.headEntry           := headEntry
  io.head1Entry          := eHead1
  io.storeEntry          := makeCommit(io.storeRetireIdx)

  val headValid = headEntry.valid
  val headExc   = headValid && headEntry.exc

  def entryNextPc(e: CommitEntry): UInt = {
    val op = e.info.opClass
    Mux(
      op === OpClass.store,
      e.pc + e.len,
      Mux(
        op === OpClass.branch,
        Mux(e.taken, e.pc + e.info.imm, e.pc + e.len),
        Mux(op === OpClass.jal, e.pc + e.info.imm, e.compTarget),
      ),
    )
  }

  def encode3(a: Bool, b: Bool, c: Bool): UInt =
    Mux(c, 3.U(2.W), Mux(b, 2.U(2.W), Mux(a, 1.U(2.W), 0.U(2.W))))

  val headIsStore  = headEntry.info.opClass === OpClass.store
  val headCommitOk = headValid && headEntry.done && !headEntry.exc &&
    (!headIsStore ||
      (io.storeRetire && io.storeRetireIdx === head))
  val canCommit0 = headCommitOk && !io.trapValid
  val branchDist = (io.branchFlushIdx - head)(RobConfig.IdxWidth - 1, 0)
  val survivors  = Cat(0.U(1.W), branchDist) + 1.U
  val canCommit1 =
    canCommit0 && count > 1.U && eHead1.valid && eHead1.done && !eHead1.exc &&
      eHead1.info.opClass =/= OpClass.store &&
      (!io.branchFlush || survivors > 1.U)
  val commitCount =
    Cat(0.U(1.W), canCommit0.asUInt) + Cat(0.U(1.W), canCommit1.asUInt)
  val headNextVal =
    Mux(io.trapValid, 0.U, (head + commitCount)(RobConfig.IdxWidth - 1, 0))
  headGeMask := VecInit(
    Seq.tabulate(robDepth)(i => i.U >= headNextVal),
  ).asUInt

  io.canCommit0  := canCommit0
  io.canCommit1  := canCommit1
  io.commitCount := commitCount

  io.serialAtHead := headValid && !headEntry.done && !headEntry.exc &&
    (headEntry.info.opClass === OpClass.csr ||
      headEntry.info.opClass === OpClass.system)

  regFile.io.readAddr     := io.intReadAddr
  regFile.io.readHold     := io.intReadHold
  regFile.io.archReadAddr := headDecode.info.rs1
  io.intReadData          := regFile.io.readData
  io.headSrc1Val          := regFile.io.archReadData
  io.intRegs              := regFile.io.regs
  if (p.ExtF) {
    val fp = fpRegFile.get
    fp.io.readAddr := io.fpReadAddr
    io.fpReadData  := fp.io.readData
    io.fpRegs      := fp.io.regs
  } else {
    io.fpReadData := 0.U.asTypeOf(Vec(6, UInt(32.W)))
    io.fpRegs     := 0.U.asTypeOf(Vec(32, UInt(32.W)))
  }

  for (i <- 0 until robDepth) {
    io.storeView(i).valid := issue(i).valid && issue(i).done &&
      issue(i).opClass === OpClass.store
    io.storeView(i).targetAddr := valueTbl(i).target
    io.storeView(i).result     := valueTbl(i).result
    io.storeView(i).stStrb     := issue(i).stStrb
  }
  io.headStore.ready := headValid && headEntry.done && !headEntry.exc &&
    headIsStore
  io.headStore.targetAddr := headEntry.compTarget
  io.headStore.result     := headEntry.result
  io.headStore.stStrb     := headEntry.stStrb
  io.ratView              := rat
  io.fratView             := frat
  io.head                 := head
  io.headGeMask           := headGeMask
  io.pendingCtrlMask      := pendingCtrl
  io.pendingStoreMask     := pendingStore
  io.pendingSerialMask    := pendingSerial
  io.tail                 := tail
  io.count                := count
  io.archPc               := archPc
  io.serializeActive      := serializeActive

  regFile.io.write(0).valid :=
    canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U
  regFile.io.write(0).bits.addr := headEntry.info.rd
  regFile.io.write(0).bits.data := headEntry.result
  regFile.io.write(1).valid     :=
    canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U
  regFile.io.write(1).bits.addr := eHead1.info.rd
  regFile.io.write(1).bits.data := eHead1.result

  if (p.ExtF) {
    val fp = fpRegFile.get
    fp.io.write(0).valid     := canCommit0 && headEntry.info.writeFpRd
    fp.io.write(0).bits.addr := headEntry.info.rd
    fp.io.write(0).bits.data := headEntry.result
    fp.io.write(1).valid     := canCommit1 && eHead1.info.writeFpRd
    fp.io.write(1).bits.addr := eHead1.info.rd
    fp.io.write(1).bits.data := eHead1.result
  }

  // RAT rebuild for branch flush.
  val serializeDist     = (serializeId - head)(RobConfig.IdxWidth - 1, 0)
  val serializeSurvives =
    serializeActive && serializeDist <= branchDist

  val ratFlushed =
    WireDefault(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  val fratFlushed =
    WireDefault(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  for (r <- 0 until 32) {
    ratFlushed(r).valid  := false.B
    ratFlushed(r).id     := 0.U
    fratFlushed(r).valid := false.B
    fratFlushed(r).id    := 0.U
  }
  if (!p.ExtF) {
    val surv = Wire(Vec(robDepth, Bool()))
    val rdOh = Wire(Vec(robDepth, UInt(32.W)))
    for (i <- 0 until robDepth) {
      val idx       = (head + i.U)(RobConfig.IdxWidth - 1, 0)
      val e         = issue(idx)
      val d         = decodeTbl(idx)
      val committed = (canCommit0 && idx === head) ||
        (canCommit1 && idx === headNext)
      surv(i) := i.U < survivors && e.valid && !committed &&
        d.info.writeRd && d.info.rd =/= 0.U
      rdOh(i) := UIntToOH(d.info.rd, 32)
    }
    val base = (head + (robDepth - 1).U)(RobConfig.IdxWidth - 1, 0)
    for (r <- 1 until 32) {
      val hits   = VecInit(Seq.tabulate(robDepth)(i => surv(i) && rdOh(i)(r)))
      val rev    = VecInit(hits.reverse).asUInt
      val any    = rev.orR
      val off    = PriorityEncoder(rev)
      val chosen = base - off
      ratFlushed(r).valid := any
      ratFlushed(r).id    := Mux(any, chosen, 0.U)
    }
  } else {
    for (i <- 0 until robDepth) {
      val idx       = (head + i.U)(RobConfig.IdxWidth - 1, 0)
      val e         = issue(idx)
      val d         = decodeTbl(idx)
      val committed = (canCommit0 && idx === head) ||
        (canCommit1 && idx === headNext)
      when(i.U < survivors && e.valid && !committed &&
        d.info.writeRd && d.info.rd =/= 0.U) {
        ratFlushed(d.info.rd).valid := true.B
        ratFlushed(d.info.rd).id    := idx
      }
      when(i.U < survivors && e.valid && !committed && d.info.writeFpRd) {
        fratFlushed(d.info.rd).valid := true.B
        fratFlushed(d.info.rd).id    := idx
      }
    }
  }

  def wakeReady(ready: Bool, mapped: Bool, tag: UInt): Bool = {
    var out = ready
    for (k <- 0 until io.compPorts) {
      val hit = io.comp(k).valid && !io.comp(k).exc && !ready && mapped &&
        tag === io.comp(k).idx
      out = out || hit
    }
    out
  }

  def isCtrlClass(op: OpClass.Type): Bool =
    op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr

  def isFastClass(op: OpClass.Type): Bool =
    op === OpClass.alu || op === OpClass.lui || op === OpClass.auipc ||
      isCtrlClass(op)

  def allocIssue(a: AllocEntry): IssueEntry = {
    val e = WireDefault(0.U.asTypeOf(new IssueEntry))
    e.valid    := true.B
    e.done     := false.B
    e.issued   := false.B
    e.exc      := a.exc
    e.cause    := a.cause
    e.taken    := false.B
    e.stStrb   := 0.U
    e.opClass  := a.info.opClass
    e.funct3   := a.info.funct3
    e.useRs1   := a.info.useRs1
    e.useRs2   := a.info.useRs2
    e.useFpRs1 := a.info.useFpRs1
    e.useFpRs2 := a.info.useFpRs2
    e.useFpRs3 := a.info.useFpRs3
    e.laneFast := isFastClass(a.info.opClass)
    e.laneCtrl := isCtrlClass(a.info.opClass)
    e.laneLoad := a.info.opClass === OpClass.load
    e.laneLsu  := a.info.opClass === OpClass.load ||
      a.info.opClass === OpClass.store
    e.laneMduFast := a.info.opClass === OpClass.mdu && !a.info.funct3(2)
    e.laneMduSlow := a.info.opClass === OpClass.mdu && a.info.funct3(2)
    e.laneFp      := a.info.opClass === OpClass.fp
    e.laneSerial  := a.exc || a.info.opClass === OpClass.csr ||
      a.info.opClass === OpClass.system
    e.rs1          := a.info.rs1
    e.rs2          := a.info.rs2
    e.rs3          := a.info.rs3
    e.src1Ready    := wakeReady(a.src1Ready, a.src1Mapped, a.src1Tag)
    e.src2Ready    := wakeReady(a.src2Ready, a.src2Mapped, a.src2Tag)
    e.src1Mapped   := a.src1Mapped
    e.src2Mapped   := a.src2Mapped
    e.src1Tag      := a.src1Tag
    e.src2Tag      := a.src2Tag
    e.fpSrc1Ready  := wakeReady(a.fpSrc1Ready, a.fpSrc1Mapped, a.fpSrc1Tag)
    e.fpSrc2Ready  := wakeReady(a.fpSrc2Ready, a.fpSrc2Mapped, a.fpSrc2Tag)
    e.fpSrc3Ready  := wakeReady(a.fpSrc3Ready, a.fpSrc3Mapped, a.fpSrc3Tag)
    e.fpSrc1Mapped := a.fpSrc1Mapped
    e.fpSrc2Mapped := a.fpSrc2Mapped
    e.fpSrc3Mapped := a.fpSrc3Mapped
    e.fpSrc1Tag    := a.fpSrc1Tag
    e.fpSrc2Tag    := a.fpSrc2Tag
    e.fpSrc3Tag    := a.fpSrc3Tag
    e
  }

  def allocDecode(a: AllocEntry): DecodeEntry = {
    val d = WireDefault(0.U.asTypeOf(new DecodeEntry))
    d.pc   := a.pc
    d.inst := a.inst
    d.len  := a.len
    d.info := a.info
    d
  }

  def allocBranch(a: AllocEntry): BranchMetaEntry = {
    val b = WireDefault(0.U.asTypeOf(new BranchMetaEntry))
    b.predTarget   := a.predTarget
    b.predTaken    := a.predTaken
    b.predBhtIndex := a.predBhtIndex
    b.predRasPtr   := a.predRasPtr
    b
  }

  // Completion, wakeup and allocation updates.
  when(!io.trapValid) {
    for (i <- 0 until robDepth) {
      val e = issue(i)
      issue(i).src1Ready := wakeReady(e.src1Ready, e.src1Mapped, e.src1Tag)
      issue(i).src2Ready := wakeReady(e.src2Ready, e.src2Mapped, e.src2Tag)
      if (p.ExtF) {
        issue(i).fpSrc1Ready :=
          wakeReady(e.fpSrc1Ready, e.fpSrc1Mapped, e.fpSrc1Tag)
        issue(i).fpSrc2Ready :=
          wakeReady(e.fpSrc2Ready, e.fpSrc2Mapped, e.fpSrc2Tag)
        issue(i).fpSrc3Ready :=
          wakeReady(e.fpSrc3Ready, e.fpSrc3Mapped, e.fpSrc3Tag)
      }
    }

    for (k <- 0 until io.compPorts) {
      val c = io.comp(k)
      when(c.valid) {
        issue(c.idx).done   := true.B
        issue(c.idx).issued := true.B
        issue(c.idx).taken  := c.taken
        when(c.exc) {
          issue(c.idx).exc   := true.B
          issue(c.idx).cause := c.cause
        }
        when(c.store) {
          issue(c.idx).stStrb := c.stStrb
        }
        valueTbl(c.idx).result := c.result
        valueTbl(c.idx).target := c.nextPc
        if (p.ExtF) {
          valueTbl(c.idx).fflags := c.fflags
        }
      }
    }

    def oneAt(idx: UInt, en: Bool): UInt =
      Mux(en, UIntToOH(idx, robDepth), 0.U(robDepth.W))
    val alloc0Ctrl   = io.disp1 && isCtrlClass(io.allocEntry0.info.opClass)
    val alloc0Store  = io.disp1 && io.allocEntry0.info.opClass === OpClass.store
    val alloc0Serial = io.disp1 &&
      (io.allocEntry0.exc || io.allocEntry0.info.opClass === OpClass.csr ||
        io.allocEntry0.info.opClass === OpClass.system)
    val alloc1Ctrl   = io.disp2 && isCtrlClass(io.allocEntry1.info.opClass)
    val alloc1Store  = io.disp2 && io.allocEntry1.info.opClass === OpClass.store
    val alloc1Serial = io.disp2 &&
      (io.allocEntry1.exc || io.allocEntry1.info.opClass === OpClass.csr ||
        io.allocEntry1.info.opClass === OpClass.system)
    val alloc0MaskCtrl   = oneAt(tail, alloc0Ctrl)
    val alloc1MaskCtrl   = oneAt(tailNext, alloc1Ctrl)
    val alloc0MaskStore  = oneAt(tail, alloc0Store)
    val alloc1MaskStore  = oneAt(tailNext, alloc1Store)
    val alloc0MaskSerial = oneAt(tail, alloc0Serial)
    val alloc1MaskSerial = oneAt(tailNext, alloc1Serial)

    val claimMaskNow    = io.claimMask
    val allocCtrlMask   = alloc0MaskCtrl | alloc1MaskCtrl
    val allocStoreMask  = alloc0MaskStore | alloc1MaskStore
    val allocSerialMask = alloc0MaskSerial | alloc1MaskSerial

    for (i <- 0 until robDepth) {
      when(claimMaskNow(i)) {
        issue(i).issued := true.B
      }
    }

    when(io.disp1) {
      issue(tail)           := allocIssue(io.allocEntry0)
      decodeTbl(tail)       := allocDecode(io.allocEntry0)
      branchTbl(tail)       := allocBranch(io.allocEntry0)
      valueTbl(tail).result := io.allocEntry0.initialResult
      valueTbl(tail).target := 0.U
      if (p.ExtF) {
        valueTbl(tail).fflags := 0.U
      }
    }
    when(io.disp2) {
      issue(tailNext)           := allocIssue(io.allocEntry1)
      decodeTbl(tailNext)       := allocDecode(io.allocEntry1)
      branchTbl(tailNext)       := allocBranch(io.allocEntry1)
      valueTbl(tailNext).result := io.allocEntry1.initialResult
      valueTbl(tailNext).target := 0.U
      if (p.ExtF) {
        valueTbl(tailNext).fflags := 0.U
      }
    }
    when(io.startValid) {
      issue(io.startIdx).issued := true.B
    }
    when(io.startValidExu) {
      issue(io.startIdxExu).issued := true.B
    }

    val flushKill = Wire(Vec(robDepth, Bool()))
    for (i <- 0 until robDepth) {
      val dist = (i.U(RobConfig.IdxWidth.W) - head)(RobConfig.IdxWidth - 1, 0)
      flushKill(i) := issue(i).valid && dist > branchDist
    }
    val flushMask  = flushKill.asUInt
    val commitMask =
      Mux(canCommit0, oneAt(head, true.B), 0.U(robDepth.W)) |
        Mux(canCommit1, oneAt(headNext, true.B), 0.U(robDepth.W))

    val flushOrCommitMask = Mux(io.branchFlush, flushMask, 0.U) | commitMask
    when(io.branchFlush) {
      for (i <- 0 until robDepth) {
        when(flushKill(i)) {
          issue(i).valid := false.B
        }
      }
      when(canCommit0) {
        issue(head).valid := false.B
      }
      when(canCommit1) {
        issue(headNext).valid := false.B
      }
    }.otherwise {
      when(canCommit0) {
        issue(head).valid := false.B
      }
      when(canCommit1) {
        issue(headNext).valid := false.B
      }
    }
    pendingCtrl :=
      (pendingCtrl | allocCtrlMask) & ~claimMaskNow & ~flushOrCommitMask
    pendingStore :=
      (pendingStore | allocStoreMask) & ~claimMaskNow & ~flushOrCommitMask
    pendingSerial :=
      (pendingSerial | allocSerialMask) & ~claimMaskNow & ~flushOrCommitMask
  }

  // RAT updates.
  when(io.trapValid) {
    for (r <- 0 until 32) {
      rat(r).valid := false.B
      if (p.ExtF) {
        frat(r).valid := false.B
      }
    }
  }.elsewhen(io.branchFlush) {
    rat := ratFlushed
    if (p.ExtF) {
      frat := fratFlushed
    }
  }.otherwise {
    when(canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U &&
      rat(headEntry.info.rd).valid && rat(headEntry.info.rd).id === head) {
      rat(headEntry.info.rd).valid := false.B
    }
    when(canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U &&
      rat(eHead1.info.rd).valid && rat(eHead1.info.rd).id === headNext) {
      rat(eHead1.info.rd).valid := false.B
    }
    when(io.disp1 && io.allocEntry0.info.writeRd &&
      io.allocEntry0.info.rd =/= 0.U) {
      rat(io.allocEntry0.info.rd).valid := true.B
      rat(io.allocEntry0.info.rd).id    := tail
    }
    when(io.disp2 && io.allocEntry1.info.writeRd &&
      io.allocEntry1.info.rd =/= 0.U) {
      rat(io.allocEntry1.info.rd).valid := true.B
      rat(io.allocEntry1.info.rd).id    := tailNext
    }
    if (p.ExtF) {
      when(canCommit0 && headEntry.info.writeFpRd &&
        frat(headEntry.info.rd).valid && frat(headEntry.info.rd).id === head) {
        frat(headEntry.info.rd).valid := false.B
      }
      when(canCommit1 && eHead1.info.writeFpRd &&
        frat(eHead1.info.rd).valid && frat(eHead1.info.rd).id === headNext) {
        frat(eHead1.info.rd).valid := false.B
      }
      when(io.disp1 && io.allocEntry0.info.writeFpRd) {
        frat(io.allocEntry0.info.rd).valid := true.B
        frat(io.allocEntry0.info.rd).id    := tail
      }
      when(io.disp2 && io.allocEntry1.info.writeFpRd) {
        frat(io.allocEntry1.info.rd).valid := true.B
        frat(io.allocEntry1.info.rd).id    := tailNext
      }
    }
  }

  // Pointers and architectural state.
  when(io.trapValid) {
    head            := 0.U
    tail            := 0.U
    count           := 0.U
    archPc          := io.trapPc
    serializeActive := false.B
    pendingCtrl     := 0.U
    pendingStore    := 0.U
    pendingSerial   := 0.U
    for (i <- 0 until robDepth) {
      issue(i).valid := false.B
    }
  }.elsewhen(io.branchFlush) {
    val newTail = (io.branchFlushIdx + 1.U)(RobConfig.IdxWidth - 1, 0)
    head  := (head + commitCount)(RobConfig.IdxWidth - 1, 0)
    tail  := newTail
    count := (survivors - commitCount)(RobConfig.CountWidth - 1, 0)
    when(!serializeSurvives || (canCommit0 && head === serializeId) ||
      (canCommit1 && headNext === serializeId)) {
      serializeActive := false.B
    }
    when(canCommit1) {
      archPc := entryNextPc(eHead1)
    }.elsewhen(canCommit0) {
      archPc := entryNextPc(headEntry)
    }
  }.otherwise {
    head := (head + commitCount)(RobConfig.IdxWidth - 1, 0)
    tail :=
      (tail + Cat(0.U(1.W), io.disp1.asUInt) +
        Cat(0.U(1.W), io.disp2.asUInt))(RobConfig.IdxWidth - 1, 0)
    count :=
      (count - commitCount + Cat(0.U(1.W), io.disp1.asUInt) +
        Cat(0.U(1.W), io.disp2.asUInt))(RobConfig.CountWidth - 1, 0)

    when(io.disp1 && io.firstSerial) {
      serializeActive := true.B
      serializeId     := tail
    }.elsewhen((canCommit0 && head === serializeId) ||
      (canCommit1 && headNext === serializeId)) {
      serializeActive := false.B
    }

    when(canCommit1) {
      archPc := entryNextPc(eHead1)
    }.elsewhen(canCommit0) {
      archPc := entryNextPc(headEntry)
    }
  }
}
