package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class FetchMetaQueueIO(implicit p: HamshotParameters[_]) extends Bundle {
  val flush        = Input(Bool())
  val flushGranted = Input(Bool())
  val push         = Input(Bool())
  val pushSkip     = Input(UInt(3.W))
  val pop          = Input(Bool())

  val front = Output(new FetchMeta)
  val count = Output(UInt(3.W))
}

/** Four-entry FIFO tracking skipping and stale state of in-flight fetch packets. */
class FetchMetaQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new FetchMetaQueueIO)

  private val cacheOn = p.L1Cache.I.Enabled

  private val entries =
    RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new FetchMeta))))
  private val head  = RegInit(0.U(2.W))
  private val tail  = RegInit(0.U(2.W))
  private val count = RegInit(0.U(3.W))

  io.front := entries(head)
  io.count := count

  if (cacheOn) {
    when(io.flushGranted) {
      head  := 0.U
      tail  := Mux(io.push, 1.U(2.W), 0.U)
      count := Mux(io.push, 1.U(3.W), 0.U)
      for (i <- 0 until 4) {
        entries(i).stale := true.B
      }
      when(io.push) {
        entries(0).stale := false.B
        entries(0).skip  := io.pushSkip
      }
    }.otherwise {
      when(io.push) {
        tail := (tail + 1.U)(1, 0)
      }
      when(io.pop) {
        head := (head + 1.U)(1, 0)
      }
      count := count - io.pop.asUInt + io.push.asUInt
      for (i <- 0 until 4) {
        when(io.flush) {
          entries(i).stale := true.B
        }
        when(io.push && tail === i.U) {
          entries(i).stale := false.B
          entries(i).skip  := io.pushSkip
        }
      }
    }
  } else {
    when(io.push) {
      tail := (tail + 1.U)(1, 0)
    }
    when(io.pop) {
      head := (head + 1.U)(1, 0)
    }
    count := count - io.pop.asUInt + io.push.asUInt
    for (i <- 0 until 4) {
      when(io.flush) {
        entries(i).stale := true.B
      }
      when(io.push && tail === i.U) {
        entries(i).stale := false.B
        entries(i).skip  := io.pushSkip
      }
    }
  }
}
