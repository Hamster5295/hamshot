package hamshot.core.rob

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.isa.OpClass

class IssueQueueIO(implicit p: HamshotParameters[_]) extends Bundle {
  val alloc   = Input(Vec(2, Valid(new DispatchEntry)))
  val token   = Input(Vec(2, new IssueToken))
  val waitSrc =
    Input(Vec(2, Vec(if (p.ExtF) 3 else 2, UInt(p.PhysWidth.W))))
  val rawDep     = Input(Vec(2, Vec(if (p.ExtF) 3 else 2, Bool())))
  val dest       = Input(Vec(2, UInt(p.PhysWidth.W)))
  val wake       = Input(Vec(6, Valid(UInt(p.PhysWidth.W))))
  val wakeSerial = Input(Valid(UInt(p.PhysWidth.W)))
  val head       = Input(UInt(RobConfig.IdxWidth.W))
  val flush      = Input(Valid(UInt(RobConfig.IdxWidth.W)))
  val trap       = Input(Bool())
  val hold       = Input(Bool())
  val issue      = Output(Vec(2, Valid(new IssueToken)))
  val space      = Output(UInt(2.W))
  val waiting    = Output(Bool())
  val ready      = Output(Bool())
}

/** Compact scheduler: only physical tags and scheduling classes are searched.
  * Each slot tracks which *other IQ slots* are older. A selected instruction
  * leaves on the edge, before its execution, and no dequeue occurs on hold.
  * The execution pair advances atomically, so stores/branches selected one
  * cycle earlier will have executed before a dependent memory op starts.
  * Issue selection builds the first and second one-hot schedules independently
  * and performs a single token read per port after selection; wake visibility
  * is shared between the slot state update and the selection-ready path.
  */
class IssueQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new IssueQueueIO)
  val n  = p.IssueDepth

  // Slot & Queue State

  class Slot extends Bundle {
    val token = new IssueToken
    val ctrl  = Bool()
  }
  val slots   = Reg(Vec(n, new Slot))
  val valid   = RegInit(0.U(n.W))
  val older   = Reg(Vec(n, UInt(n.W)))
  val waiting = Reg(Vec(n, Vec(io.token(0).src.size, Bool())))
  val busy    = RegInit(0.U(p.PhysCount.W))
  val newBusy = io.dest.map(d => UIntToOH(d, p.PhysCount)).reduce(_ | _) &
    ~1.U(p.PhysCount.W)
  val wakeMasks = io.wake.map(w =>
    Mux(w.valid, UIntToOH(w.bits, p.PhysCount), 0.U),
  )
  val earlyMasks = wakeMasks.take(2).reduce(_ | _)
  val lateMasks  = wakeMasks.drop(2).reduce(_ | _)
  val serialMask = Mux(
    io.wakeSerial.valid,
    UIntToOH(io.wakeSerial.bits, p.PhysCount),
    0.U,
  )

  // Busy & Wake Tracking

  busy := (busy & ~(lateMasks | serialMask | Mux(io.hold, 0.U, earlyMasks))) |
    newBusy
  def hitEarly(src: UInt) =
    io.wake.take(2).map(w => w.valid && w.bits === src).reduce(_ || _)
  def hitLate(src: UInt) =
    io.wake.drop(2).map(w => w.valid && w.bits === src).reduce(_ || _)

  // Allocation

  val free   = ~valid
  val grants =
    Seq(PriorityEncoderOH(free), Reverse(PriorityEncoderOH(Reverse(free))))
  io.space := Mux(!free.orR, 0.U, Mux(grants(0) === grants(1), 1.U, 2.U))
  val push = (0 until 2).map { i =>
    val a  = io.alloc(i)
    val d  = a.bits.info
    val op = d.opClass
    val s  = Wire(new Slot)
    s.token := io.token(i)
    s.ctrl := op === OpClass.branch || op === OpClass.jal || op === OpClass.jalr
    val enqueue = a.valid && !a.bits.exc && op =/= OpClass.system &&
      op =/= OpClass.csr && op =/= OpClass.atomic
    val waits = VecInit((0 until s.token.src.size).map { j =>
      val raw  = if (i == 1) io.rawDep(i)(j) else false.B
      val src  = if (i == 1) io.waitSrc(i)(j) else s.token.src(j)
      val woke = hitLate(src) || (!io.hold && hitEarly(src))
      raw || (src.orR && busy(src) && !woke)
    })
    (Mux(enqueue, grants(i), 0.U), s, waits)
  }

  // Slot Masks & Eligibility

  def mask(f: Slot => Bool) = VecInit(slots.map(f)).asUInt
  val ctrl                  = mask(_.ctrl)
  val store                 = mask(_.token.store)
  val load                  = mask(_.token.load)
  val mem                   = store | load
  val special       = mask(s => s.token.mul || s.token.div || s.token.fp)
  val operandsReady = Wire(Vec(n, Bool()))
  val eligible      = Wire(Vec(n, Bool()))
  val killed        = Wire(Vec(n, Bool()))
  for (i <- 0 until n) {
    val s         = slots(i)
    val waitState = VecInit(s.token.src.zipWithIndex.map { case (src, j) =>
      val earlyHit = hitEarly(src)
      val lateHit  = hitLate(src)
      waiting(i)(j) && !(lateHit || (!io.hold && earlyHit))
    })
    val serialHit = VecInit(s.token.src.map { src =>
      io.wakeSerial.valid && io.wakeSerial.bits === src
    })
    // Serial completions clear the busy/waiting state at the edge but do not
    // enter same-cycle issue selection: serialized instructions have no
    // younger waiters yet, and this keeps the head/CSR cone off the issue path.
    waiting(i) := VecInit(waitState.zip(serialHit).map {
      case (w, s) => w && !s
    })
    operandsReady(i) := valid(i) && !waitState.asUInt.orR
    val priorStore = (older(i) & store).orR
    eligible(i) := operandsReady(i) && (!s.token.load || !priorStore)
    killed(i)   := (s.token.idx - io.head) > (io.flush.bits - io.head)
  }

  // Issue Selection

  def oldest(candidates: UInt) = VecInit((0 until n).map(i =>
    candidates(i) && !(older(i) & candidates).orR,
  )).asUInt
  val eligibleMask = eligible.asUInt
  val first        = oldest(eligibleMask)
  val firstCtrl    = (first & ctrl).orR
  val firstMem     = (first & mem).orR
  val sAny         = eligibleMask & ~special
  val sNoMem       = sAny & ~mem
  val sNoCtrl      = sNoMem & ~ctrl
  // The ctrl/mem restrictions are independent of the first slot's class, so
  // their oldest scans run in parallel with the first-slot scan instead of
  // waiting for a serial candidate-mask mux. For the remaining branch,
  // masking out `first` from sAny yields oAny1 when first is special (it is
  // not in sAny) and oAny2 when it is ordinary (it is the oldest in sAny).
  val oNoCtrl  = oldest(sNoCtrl)
  val oNoMem   = oldest(sNoMem)
  val oAnyNext = oldest(sAny & ~first)
  val second   = Mux(
    firstCtrl,
    oNoCtrl,
    Mux(firstMem, oNoMem, oAnyNext),
  )
  val secondAny = Mux(
    firstCtrl,
    sNoCtrl.orR,
    Mux(firstMem, sNoMem.orR, (sAny & ~first).orR),
  )

  // Removal & Slot Update

  val advance =
    !io.hold && !io.flush.valid
  val remove =
    Mux(io.flush.valid, killed.asUInt, Mux(advance, first | second, 0.U))
  val remaining = valid & ~remove
  for (i <- 0 until n) {
    older(i) := older(i) & ~remove
    for (j <- 0 until 2) {
      val (grant, slot, waits) = push(j)
      when(grant(i)) {
        slots(i)   := slot
        waiting(i) := waits
        older(i)   := (if (j == 0) remaining else remaining | push.head._1)
      }
    }
  }
  valid := Mux(io.trap, 0.U, remaining | push.head._1 | push.last._1)

  // Issue Outputs

  val tokens         = slots.map(_.token)
  val issue0Bits     = Mux1H(first, tokens)
  val issue1BitsCtrl = Mux1H(oNoCtrl, tokens)
  val issue1BitsMem  = Mux1H(oNoMem, tokens)
  val issue1BitsAny  = Mux1H(oAnyNext, tokens)
  val issue1Bits     = Mux(
    firstCtrl,
    issue1BitsCtrl,
    Mux(firstMem, issue1BitsMem, issue1BitsAny),
  )
  io.issue(0).valid := advance && eligibleMask.orR
  io.issue(0).bits  := issue0Bits
  io.issue(1).valid := advance && secondAny
  io.issue(1).bits  := issue1Bits
  if (p.Sim) {
    assert(PopCount(first) <= 1.U)
    assert(PopCount(second) <= 1.U)
  }
  io.waiting := valid.orR
  io.ready   := operandsReady.asUInt.orR
}
