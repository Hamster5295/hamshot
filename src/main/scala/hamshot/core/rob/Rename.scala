package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class RenameIO(implicit p: HamshotParameter) extends Bundle {
  val alloc      = Input(Vec(2, Valid(new DispatchEntry)))
  val tail       = Input(UInt(RobConfig.IdxWidth.W))
  val token      = Output(Vec(2, new IssueToken))
  val record     = Output(Vec(2, new RenameRecord))
  val retire     = Input(Vec(2, Valid(new RenameRecord)))
  val undo       = Input(Vec(2, Valid(new RenameRecord)))
  val recovering = Input(Bool())
}

/** Two-wide speculative map. In-order retirement frees the previous mapping;
  * reverse-order undo frees the speculative mapping instead. No committed map
  * copy or ROB-wide associative recovery. p0 is never allocated or released.
  * All names initially read zero, including f0 (architectural index 32).
  */
class Rename(implicit p: HamshotParameter) extends Module {
  val io    = IO(new RenameIO)
  val rat   = RegInit(VecInit(Seq.fill(1 << p.ArchWidth)(0.U(p.PhysWidth.W))))
  val free  = RegInit(((BigInt(1) << p.PhysCount) - 2).U(p.PhysCount.W))
  val grant =
    Seq(PriorityEncoderOH(free), Reverse(PriorityEncoderOH(Reverse(free))))

  def arch(addr: UInt, fp: Bool) = if (p.ExtF) Cat(fp, addr) else addr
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
    t.idx   := io.tail + i.U
    t.pd    := rec.pd
    t.fixed := d.opClass =/= hamshot.isa.OpClass.load &&
      d.opClass =/= hamshot.isa.OpClass.fp &&
      !(d.opClass === hamshot.isa.OpClass.mdu && d.funct3(2))
    t.fast := d.opClass === hamshot.isa.OpClass.alu ||
      d.opClass === hamshot.isa.OpClass.lui ||
      d.opClass === hamshot.isa.OpClass.auipc ||
      d.opClass === hamshot.isa.OpClass.jal ||
      d.opClass === hamshot.isa.OpClass.jalr ||
      d.opClass === hamshot.isa.OpClass.branch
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
    // Undo port 0 is the youngest. Port 1 wins WAW in both directions.
    val u    = io.undo(i)
    val addr = Mux(io.recovering, Mux(u.valid, u.bits.rd, 0.U), rec.rd)
    when(addr =/= 0.U)(rat(addr) := Mux(io.recovering, u.bits.old, rec.pd))
  }
  val released = (0 until 2).map { i =>
    val r  = io.retire(i)
    val u  = io.undo(i)
    val id = Mux(
      io.recovering,
      Mux(u.valid, u.bits.pd, 0.U),
      Mux(r.valid, r.bits.old, 0.U),
    )
    UIntToOH(id, p.PhysCount)
  }.reduce(_ | _)
  val used = (0 until 2).map(i =>
    Mux(io.record(i).pd.orR, grant(i), 0.U),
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
