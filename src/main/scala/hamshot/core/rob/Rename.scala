package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class RenameIO(implicit p: HamshotParameters[_]) extends Bundle {
  val alloc   = Input(Vec(2, Valid(new DispatchEntry)))
  val tail    = Input(UInt(RobConfig.IdxWidth.W))
  val token   = Output(Vec(2, new IssueToken))
  val waitSrc = Output(Vec(2, Vec(if (p.ExtF) 3 else 2, UInt(p.PhysWidth.W))))
  val rawDep  = Output(Vec(2, Vec(if (p.ExtF) 3 else 2, Bool())))
  val record  = Output(Vec(2, new RenameRecord))
  val retire  = Input(Vec(2, Valid(new RenameRecord)))
  val undo    = Input(Vec(4, Valid(new RenameRecord)))
  val recovering = Input(Bool())
  val trapValid  = Input(Bool())
}

/** Two-wide speculative map. In-order retirement frees the previous mapping;
  * reverse-order undo frees the speculative mapping instead. No committed map
  * copy or ROB-wide associative recovery. p0 is never allocated or released.
  * All names initially read zero, including f0 (architectural index 32).
  */
class Rename(implicit p: HamshotParameters[_]) extends Module {
  val io    = IO(new RenameIO)
  val rat   = RegInit(VecInit(Seq.fill(1 << p.ArchWidth)(0.U(p.PhysWidth.W))))
  val free  = RegInit(((BigInt(1) << p.PhysCount) - 2).U(p.PhysCount.W))
  val grant =
    Seq(PriorityEncoderOH(free), Reverse(PriorityEncoderOH(Reverse(free))))

  def arch(addr: UInt, fp: Bool) = if (p.ExtF) Cat(fp, addr) else addr
  val ratWrValid                 = Wire(Vec(4, Bool()))
  val ratWrAddr                  = Wire(Vec(4, UInt(p.ArchWidth.W)))
  val ratWrData                  = Wire(Vec(4, UInt(p.PhysWidth.W)))
  val d0                         = io.alloc(0).bits.info
  val dst0                       = arch(d0.rd, d0.writeFpRd)
  val writes0                    = io.alloc(0).valid && !io.alloc(0).bits.exc &&
    (d0.writeRd || d0.writeFpRd) && dst0 =/= 0.U
  for (i <- 0 until 2) {
    val a      = io.alloc(i)
    val d      = a.bits.info
    val rec    = io.record(i)
    val dst    = arch(d.rd, d.writeFpRd)
    val writes = a.valid && !a.bits.exc && (d.writeRd || d.writeFpRd) &&
      dst =/= 0.U
    def lookup(r: UInt) = if (i == 0) rat(r)
    else Mux(r =/= 0.U && io.record(0).rd === r, io.record(0).pd, rat(r))
    rec.rd  := Mux(writes, dst, 0.U)
    rec.pd  := Mux(writes, OHToUInt(grant(i)), 0.U)
    rec.old := Mux(writes, lookup(dst), 0.U)
    val t = io.token(i)
    t.idx    := io.tail + i.U
    t.pd     := rec.pd
    t.load   := d.opClass === hamshot.isa.OpClass.load
    t.store  := d.opClass === hamshot.isa.OpClass.store
    t.mul    := d.opClass === hamshot.isa.OpClass.mdu && !d.funct3(2)
    t.div    := d.opClass === hamshot.isa.OpClass.mdu && d.funct3(2)
    t.fp     := d.opClass === hamshot.isa.OpClass.fp
    t.src(0) :=
      Mux(d.useRs1 || d.useFpRs1, lookup(arch(d.rs1, d.useFpRs1)), 0.U)
    t.src(1) :=
      Mux(d.useRs2 || d.useFpRs2, lookup(arch(d.rs2, d.useFpRs2)), 0.U)
    if (p.ExtF) t.src(2) := Mux(d.useFpRs3, lookup(arch(d.rs3, true.B)), 0.U)
    // Sources of slot 1 used for dependency checking avoid the slot-0 grant
    // mux: a same-pair RAW is known from typed architectural indices, while
    // older-map sources come directly from the registered RAT.
    val srcInfo = Seq(
      (d.useRs1 || d.useFpRs1, arch(d.rs1, d.useFpRs1)),
      (d.useRs2 || d.useFpRs2, arch(d.rs2, d.useFpRs2)),
    ) ++ (if (p.ExtF) Seq((d.useFpRs3, arch(d.rs3, true.B))) else Nil)
    for (j <- 0 until (if (p.ExtF) 3 else 2)) {
      val (use, sArch) = srcInfo(j)
      io.waitSrc(i)(j) := Mux(use, rat(sArch), 0.U)
      io.rawDep(i)(j)  :=
        (if (i == 1) writes0 && use && sArch === dst0 else false.B)
    }
    val u = io.undo(i)
    ratWrValid(i) := Mux(
      io.recovering,
      u.valid && u.bits.rd.orR,
      rec.rd.orR && !io.trapValid,
    )
    ratWrAddr(i) := Mux(io.recovering, u.bits.rd, rec.rd)
    ratWrData(i) := Mux(io.recovering, u.bits.old, rec.pd)
  }
  // Undo port 0 is the youngest; later ports are older and win WAW.
  for (i <- 2 until 4) {
    val u = io.undo(i)
    ratWrValid(i) := io.recovering && u.valid && u.bits.rd.orR
    ratWrAddr(i)  := u.bits.rd
    ratWrData(i)  := u.bits.old
  }
  for (i <- 0 until 4) {
    when(ratWrValid(i))(rat(ratWrAddr(i)) := ratWrData(i))
  }
  val retired = (0 until 2).map { i =>
    val r = io.retire(i)
    Mux(!io.recovering && r.valid, UIntToOH(r.bits.old, p.PhysCount), 0.U)
  }
  val undone = (0 until 4).map { i =>
    val u = io.undo(i)
    Mux(io.recovering && u.valid, UIntToOH(u.bits.pd, p.PhysCount), 0.U)
  }
  val released = (retired ++ undone).reduce(_ | _)
  val used     = (0 until 2).map(i =>
    Mux(io.record(i).pd.orR && !io.trapValid, grant(i), 0.U),
  ).reduce(_ | _)
  free := ((free & ~used) | released) & ~1.U(p.PhysCount.W)
  if (p.Sim) {
    // 31 (63 with F) architectural versions + 16 speculative + p0 fit.
    when(io.alloc(0).valid)(assert(free.orR && !io.recovering))
    when(io.alloc(1).valid)(assert(grant(0) =/= grant(1)))
    assert((free & released) === 0.U)
    assert(rat(0) === 0.U)
  }
}
