package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.rob.RobConfig

class LoadQueueIO(implicit p: HamshotParameters[_]) extends Bundle {
  // ROB head index used to compute load age against a branch redirect.
  val head        = Input(UInt(RobConfig.IdxWidth.W))
  val branchFlush = Flipped(Valid(UInt(RobConfig.IdxWidth.W)))
  val trapValid   = Input(Bool())

  // A push reserves the tail slot. Skipped pushes are marked killed one cycle
  // later so the bypass/direct-load path stays off the queue state update.
  val push      = Input(Bool())
  val pushEntry = Input(new LoadQueueEntry)
  val pop       = Input(Bool())
  val skipPush  = Input(Bool())

  // Queue status and head lookup. dropHead removes a killed head in the same
  // cycle it is observed; skipActive keeps the serialized LSU idle check exact.
  val empty      = Output(Bool())
  val full       = Output(Bool())
  val qHead      = Output(new LoadQueueEntry)
  val headKilled = Output(Bool())
  val dropHead   = Output(Bool())
  val skipActive = Output(Bool())
}

/** In-order load queue with ROB-index tracking and redirect kill masks.
  * Branch flushes mark younger live entries killed without compacting; a trap
  * discards all reservations. Killed heads are dropped as they surface.
  */
class LoadQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new LoadQueueIO)

  private val depth  = 8
  private val ptrW   = log2Ceil(depth)
  private val countW = log2Ceil(depth + 1)

  private val entries   = Mem(depth, new LoadQueueEntry)
  private val head      = RegInit(0.U(ptrW.W))
  private val tail      = RegInit(0.U(ptrW.W))
  private val count     = RegInit(0.U(countW.W))
  private val idx       = Reg(Vec(depth, UInt(RobConfig.IdxWidth.W)))
  private val killed    = RegInit(VecInit(Seq.fill(depth)(false.B)))
  private val skipValid = RegInit(false.B)
  private val skipSlot  = RegInit(0.U(ptrW.W))

  io.empty      := count === 0.U
  io.full       := count === depth.U
  io.qHead      := entries(head)
  io.skipActive := skipValid

  private val branchAge = io.branchFlush.bits - io.head
  private val skipHead  = skipValid && skipSlot === head
  io.headKilled := !io.empty &&
    (killed(head) || skipHead ||
      (io.branchFlush.valid &&
        LsuUtils.youngerThan(io.qHead.idx, io.head, branchAge)))
  io.dropHead := !io.empty && !io.trapValid && io.headKilled

  private val headNext = (head + 1.U)(ptrW - 1, 0)
  private val tailNext = (tail + 1.U)(ptrW - 1, 0)

  when(io.trapValid) {
    head      := 0.U
    tail      := 0.U
    count     := 0.U
    skipValid := false.B
  }.otherwise {
    // The tail slot is free whenever the queue is not full; writing it
    // unconditionally keeps the RAM enable off the forwarding/AGU path.
    when(!io.full && io.push) {
      entries.write(tail, io.pushEntry)
    }
    when(io.branchFlush.valid) {
      for (i <- 0 until depth) {
        val offset = (i.U - head)(ptrW - 1, 0)
        val live   = offset < count
        when(live && LsuUtils.youngerThan(idx(i), io.head, branchAge)) {
          killed(i) := true.B
        }
      }
    }
    when(skipValid) {
      killed(skipSlot) := true.B
    }
    when(io.push) {
      idx(tail)    := io.pushEntry.idx
      killed(tail) := false.B
    }
    skipValid := io.skipPush
    skipSlot  := tail
    when(io.push) {
      tail := tailNext
    }
    when(io.pop) {
      killed(head) := false.B
      head         := headNext
    }
    count := count + io.push.asUInt - io.pop.asUInt
  }
}
