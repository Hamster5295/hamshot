package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.exu.FpRegFile
import hamshot.isa.OpClass
import hamshot.isa.SystemOp
import hamshot.utils.CoreUtils.wrapAdd

class RobIO(implicit p: HamshotParameter) extends Bundle {
  // Allocation from the frontend.
  val disp1       = Input(Bool())
  val disp2       = Input(Bool())
  val firstSerial = Input(Bool())
  val allocEntry0 = Input(new RobEntry)
  val allocEntry1 = Input(new RobEntry)

  // Completion and issue-start updates from the execution/load-store units.
  val compPorts     = if (p.ExtF) 5 else 3
  val comp          = Input(Vec(compPorts, new Completion))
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

  // Register-file read ports for dispatch.
  val intReadAddr = Input(Vec(4, UInt(5.W)))
  val fpReadAddr  = Input(Vec(6, UInt(5.W)))
  val intReadData = Output(Vec(4, UInt(32.W)))
  val fpReadData  = Output(Vec(6, UInt(32.W)))

  // Architectural state and ROB views.
  val entries         = Output(Vec(RobConfig.Depth, new RobEntry))
  val storeView       = Output(Vec(RobConfig.Depth, new StoreViewEntry))
  val headStore       = Output(new HeadStoreView)
  val ratView         = Output(Vec(32, new RatEntry))
  val fratView        = Output(Vec(32, new RatEntry))
  val head            = Output(UInt(RobConfig.IdxWidth.W))
  val tail            = Output(UInt(RobConfig.IdxWidth.W))
  val count           = Output(UInt(RobConfig.CountWidth.W))
  val archPc          = Output(UInt(32.W))
  val serializeActive = Output(Bool())
  val intRegs         = Output(Vec(32, UInt(32.W)))
  val fpRegs          = Output(Vec(32, UInt(32.W)))

  val canCommit0  = Output(Bool())
  val canCommit1  = Output(Bool())
  val commitCount = Output(UInt(2.W))
}

/**
  * Reorder buffer, rename tables and architectural register files.
  *
  * The module owns allocation, completion/wakeup, branch-flush RAT rebuild,
  * trap clearing, in-order commit and register-file writeback. Combinational
  * ROB/RAT/register-file views are exported for the frontend, execution and
  * load-store modules; those modules only read the returned views.
  */
class Rob(implicit p: HamshotParameter) extends Module {
  val io = IO(new RobIO)

  val robDepth = RobConfig.Depth

  val rob  = RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new RobEntry))))
  val rat  = RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  val frat =
    if (p.ExtF) RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
    else WireDefault(0.U.asTypeOf(Vec(32, new RatEntry)))

  val regFile   = Module(new RegFile)
  val fpRegFile = if (p.ExtF) Some(Module(new FpRegFile)) else None

  val head   = RegInit(0.U(RobConfig.IdxWidth.W))
  val tail   = RegInit(0.U(RobConfig.IdxWidth.W))
  val count  = RegInit(0.U(RobConfig.CountWidth.W))
  val archPc = RegInit(p.ResetValue.U(32.W))

  val serializeActive = RegInit(false.B)
  val serializeId     = RegInit(0.U(RobConfig.IdxWidth.W))

  val headEntry = rob(head)
  val headNext  = (head + 1.U)(RobConfig.IdxWidth - 1, 0)
  val tailNext  = (tail + 1.U)(RobConfig.IdxWidth - 1, 0)

  val headValid = headEntry.valid
  val headExc   = headValid && headEntry.exc

  def entryNextPc(e: RobEntry): UInt =
    Mux(e.info.opClass === OpClass.store, e.pc + e.len, e.targetAddr)

  def encode3(a: Bool, b: Bool, c: Bool): UInt =
    Mux(c, 3.U(2.W), Mux(b, 2.U(2.W), Mux(a, 1.U(2.W), 0.U(2.W))))

  def select4(old: UInt, d0: UInt, d1: UInt, d2: UInt, sel: UInt): UInt =
    Mux(sel(1), Mux(sel(0), d2, d1), Mux(sel(0), d0, old))

  val headIsStore  = headEntry.info.opClass === OpClass.store
  val headCommitOk = headValid && headEntry.done && !headEntry.exc &&
    (!headIsStore ||
      (io.storeRetire && io.storeRetireIdx === head))
  val canCommit0 = headCommitOk && !io.trapValid && !io.branchFlush
  val eHead1     = rob(headNext)
  val canCommit1 =
    canCommit0 && count > 1.U && eHead1.valid && eHead1.done && !eHead1.exc &&
      eHead1.info.opClass =/= OpClass.store
  val commitCount =
    Cat(0.U(1.W), canCommit0.asUInt) + Cat(0.U(1.W), canCommit1.asUInt)

  io.canCommit0  := canCommit0
  io.canCommit1  := canCommit1
  io.commitCount := commitCount

  regFile.io.readAddr := io.intReadAddr
  io.intReadData      := regFile.io.readData
  io.intRegs          := regFile.io.regs
  if (p.ExtF) {
    val fp = fpRegFile.get
    fp.io.readAddr := io.fpReadAddr
    io.fpReadData  := fp.io.readData
    io.fpRegs      := fp.io.regs
  } else {
    io.fpReadData := 0.U.asTypeOf(Vec(6, UInt(32.W)))
    io.fpRegs     := 0.U.asTypeOf(Vec(32, UInt(32.W)))
  }
  io.entries := rob
  for (i <- 0 until robDepth) {
    val e = rob(i)
    io.storeView(i).valid := e.valid && e.done &&
      e.info.opClass === OpClass.store
    io.storeView(i).targetAddr := e.targetAddr
    io.storeView(i).result     := e.result
    io.storeView(i).stStrb     := e.stStrb
  }
  io.headStore.ready := headValid && headEntry.done && !headEntry.exc &&
    headIsStore
  io.headStore.targetAddr := headEntry.targetAddr
  io.headStore.result     := headEntry.result
  io.headStore.stStrb     := headEntry.stStrb
  io.ratView              := rat
  io.fratView             := frat
  io.head                 := head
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
  val branchDist        = (io.branchFlushIdx - head)(RobConfig.IdxWidth - 1, 0)
  val survivors         = Cat(0.U(1.W), branchDist) + 1.U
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
      val idx = (head + i.U)(RobConfig.IdxWidth - 1, 0)
      val e   = rob(idx)
      surv(i) := i.U < survivors && e.valid && e.info.writeRd &&
        e.info.rd =/= 0.U
      rdOh(i) := UIntToOH(e.info.rd, 32)
    }
    val base = (head + (robDepth - 1).U)(RobConfig.IdxWidth - 1, 0)
    for (r <- 1 until 32) {
      val hits = VecInit(Seq.tabulate(robDepth)(i => surv(i) && rdOh(i)(r)))
      val rev  = VecInit(hits.reverse).asUInt
      val any  = rev.orR
      val off  = PriorityEncoder(rev)
      ratFlushed(r).valid := any
      ratFlushed(r).id    := Mux(any, base - off, 0.U)
    }
  } else {
    for (i <- 0 until robDepth) {
      val idx = (head + i.U)(RobConfig.IdxWidth - 1, 0)
      when(i.U < survivors && rob(idx).valid && rob(idx).info.writeRd &&
        rob(idx).info.rd =/= 0.U) {
        ratFlushed(rob(idx).info.rd).valid := true.B
        ratFlushed(rob(idx).info.rd).id    := idx
      }
      when(i.U < survivors && rob(idx).valid && rob(idx).info.writeFpRd) {
        fratFlushed(rob(idx).info.rd).valid := true.B
        fratFlushed(rob(idx).info.rd).id    := idx
      }
    }
  }

  // Completion, wakeup and allocation updates.
  when(!io.trapValid) {
    if (!p.ExtF) {
      val vValid  = WireDefault(VecInit(Seq.fill(3)(false.B)))
      val vResult = WireDefault(VecInit(Seq.fill(3)(0.U(32.W))))
      val vTarget = WireDefault(VecInit(Seq.fill(3)(0.U(32.W))))
      val vCause  = WireDefault(VecInit(Seq.fill(3)(0.U(6.W))))
      val vStStrb = WireDefault(VecInit(Seq.fill(3)(0.U(4.W))))
      for (k <- 0 until 3) {
        vValid(k)  := io.comp(k).valid && !io.comp(k).exc
        vResult(k) := Mux(
          io.comp(k).exc,
          io.comp(k).tval,
          Mux(io.comp(k).store, io.comp(k).stData, io.comp(k).result),
        )
        vTarget(k) :=
          Mux(io.comp(k).store, io.comp(k).stAddr, io.comp(k).nextPc)
        vCause(k)  := io.comp(k).cause
        vStStrb(k) := io.comp(k).stStrb
      }
      for (i <- 0 until robDepth) {
        val e  = rob(i)
        val h1 = VecInit(Seq.tabulate(3)(k =>
          vValid(k) && !e.src1Ready && e.src1Tag === io.comp(k).idx,
        ))
        val s1 = encode3(h1(0), h1(1), h1(2))
        val h2 = VecInit(Seq.tabulate(3)(k =>
          vValid(k) && !e.src2Ready && e.src2Tag === io.comp(k).idx,
        ))
        val s2 = encode3(h2(0), h2(1), h2(2))
        rob(i).src1Ready := e.src1Ready || (s1 =/= 0.U)
        rob(i).src2Ready := e.src2Ready || (s2 =/= 0.U)
        rob(i).src1Val   := select4(
          e.src1Val,
          io.comp(0).result,
          io.comp(1).result,
          io.comp(2).result,
          s1,
        )
        rob(i).src2Val := select4(
          e.src2Val,
          io.comp(0).result,
          io.comp(1).result,
          io.comp(2).result,
          s2,
        )
        val hit = VecInit(Seq.tabulate(3)(k =>
          io.comp(k).valid && io.comp(k).idx === i.U,
        ))
        val sel = encode3(hit(0), hit(1), hit(2))
        rob(i).done   := e.done || (sel =/= 0.U)
        rob(i).result :=
          select4(e.result, vResult(0), vResult(1), vResult(2), sel)
        rob(i).targetAddr :=
          select4(e.targetAddr, vTarget(0), vTarget(1), vTarget(2), sel)
        rob(i).taken := select4(
          e.taken.asUInt,
          io.comp(0).taken.asUInt,
          io.comp(1).taken.asUInt,
          io.comp(2).taken.asUInt,
          sel,
        ).asBool
        val storeHit = VecInit(Seq.tabulate(3)(k =>
          hit(k) && io.comp(k).store,
        ))
        val storeSel = encode3(storeHit(0), storeHit(1), storeHit(2))
        rob(i).stStrb :=
          select4(e.stStrb, vStStrb(0), vStStrb(1), vStStrb(2), storeSel)
        val excHit = VecInit(Seq.tabulate(3)(k =>
          hit(k) && io.comp(k).exc,
        ))
        val excSel = encode3(excHit(0), excHit(1), excHit(2))
        rob(i).exc   := e.exc || (excSel =/= 0.U)
        rob(i).cause :=
          select4(e.cause, vCause(0), vCause(1), vCause(2), excSel)
      }
    } else {
      // Wake up existing consumers before completion writes, so a completing
      // entry's result always wins over its own source update in the same cycle.
      for (i <- 0 until robDepth) {
        for (k <- 0 until io.compPorts) {
          when(io.comp(k).valid && !io.comp(k).exc) {
            when(!rob(i).src1Ready && rob(i).src1Tag === io.comp(k).idx) {
              rob(i).src1Ready := true.B
              rob(i).src1Val   := io.comp(k).result
            }
            when(!rob(i).src2Ready && rob(i).src2Tag === io.comp(k).idx) {
              rob(i).src2Ready := true.B
              rob(i).src2Val   := io.comp(k).result
            }
            if (p.ExtF) {
              when(!rob(i).fpSrc1Ready && rob(i).fpSrc1Tag === io.comp(k).idx) {
                rob(i).fpSrc1Ready := true.B
                rob(i).fpSrc1Val   := io.comp(k).result
              }
              when(!rob(i).fpSrc2Ready && rob(i).fpSrc2Tag === io.comp(k).idx) {
                rob(i).fpSrc2Ready := true.B
                rob(i).fpSrc2Val   := io.comp(k).result
              }
              when(!rob(i).fpSrc3Ready && rob(i).fpSrc3Tag === io.comp(k).idx) {
                rob(i).fpSrc3Ready := true.B
                rob(i).fpSrc3Val   := io.comp(k).result
              }
            }
          }
        }
      }

      for (k <- 0 until io.compPorts) {
        when(io.comp(k).valid) {
          rob(io.comp(k).idx).done   := true.B
          rob(io.comp(k).idx).issued := true.B
          rob(io.comp(k).idx).result :=
            Mux(
              io.comp(k).exc,
              io.comp(k).tval,
              Mux(io.comp(k).store, io.comp(k).stData, io.comp(k).result),
            )
          rob(io.comp(k).idx).targetAddr :=
            Mux(io.comp(k).store, io.comp(k).stAddr, io.comp(k).nextPc)
          if (p.ExtF) {
            rob(io.comp(k).idx).fflags := io.comp(k).fflags
          }
          rob(io.comp(k).idx).taken := io.comp(k).taken
          when(io.comp(k).exc) {
            rob(io.comp(k).idx).exc   := true.B
            rob(io.comp(k).idx).cause := io.comp(k).cause
          }
          when(io.comp(k).store) {
            rob(io.comp(k).idx).store  := true.B
            rob(io.comp(k).idx).stStrb := io.comp(k).stStrb
          }
        }
      }

    }

    def wakeupEntry(in: RobEntry): RobEntry = {
      val out = WireDefault(in)
      if (!p.ExtF) {
        val vv = WireDefault(VecInit(Seq.fill(3)(false.B)))
        for (k <- 0 until 3) {
          vv(k) := io.comp(k).valid && !io.comp(k).exc
        }
        val h1 = VecInit(Seq.tabulate(3)(k =>
          vv(k) && !in.src1Ready && in.src1Tag === io.comp(k).idx,
        ))
        val s1 = encode3(h1(0), h1(1), h1(2))
        out.src1Ready := in.src1Ready || (s1 =/= 0.U)
        out.src1Val   := select4(
          in.src1Val,
          io.comp(0).result,
          io.comp(1).result,
          io.comp(2).result,
          s1,
        )
        val h2 = VecInit(Seq.tabulate(3)(k =>
          vv(k) && !in.src2Ready && in.src2Tag === io.comp(k).idx,
        ))
        val s2 = encode3(h2(0), h2(1), h2(2))
        out.src2Ready := in.src2Ready || (s2 =/= 0.U)
        out.src2Val   := select4(
          in.src2Val,
          io.comp(0).result,
          io.comp(1).result,
          io.comp(2).result,
          s2,
        )
      } else {
        for (k <- 0 until io.compPorts) {
          when(io.comp(k).valid && !io.comp(k).exc) {
            when(!in.src1Ready && in.src1Tag === io.comp(k).idx) {
              out.src1Ready := true.B
              out.src1Val   := io.comp(k).result
            }
            when(!in.src2Ready && in.src2Tag === io.comp(k).idx) {
              out.src2Ready := true.B
              out.src2Val   := io.comp(k).result
            }
            when(!in.fpSrc1Ready && in.fpSrc1Tag === io.comp(k).idx) {
              out.fpSrc1Ready := true.B
              out.fpSrc1Val   := io.comp(k).result
            }
            when(!in.fpSrc2Ready && in.fpSrc2Tag === io.comp(k).idx) {
              out.fpSrc2Ready := true.B
              out.fpSrc2Val   := io.comp(k).result
            }
            when(!in.fpSrc3Ready && in.fpSrc3Tag === io.comp(k).idx) {
              out.fpSrc3Ready := true.B
              out.fpSrc3Val   := io.comp(k).result
            }
          }
        }
      }
      out
    }

    when(io.disp1) {
      rob(tail) := wakeupEntry(io.allocEntry0)
    }
    when(io.disp2) {
      rob(tailNext) := wakeupEntry(io.allocEntry1)
    }
    when(io.startValid) {
      rob(io.startIdx).issued := true.B
    }
    when(io.startValidExu) {
      rob(io.startIdxExu).issued := true.B
    }

    when(io.branchFlush) {
      for (i <- 0 until robDepth) {
        val dist = (i.U(RobConfig.IdxWidth.W) - head)(RobConfig.IdxWidth - 1, 0)
        when(rob(i).valid && dist > branchDist) {
          rob(i).valid := false.B
        }
      }
    }.otherwise {
      when(canCommit0) {
        rob(head).valid := false.B
      }
      when(canCommit1) {
        rob(headNext).valid := false.B
      }
    }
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
    for (i <- 0 until robDepth) {
      rob(i).valid := false.B
    }
  }.elsewhen(io.branchFlush) {
    val newTail = (io.branchFlushIdx + 1.U)(RobConfig.IdxWidth - 1, 0)
    tail  := newTail
    count := survivors
    when(!serializeSurvives) {
      serializeActive := false.B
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
