package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class FetchMetaQueueIO(implicit p: HamshotParameter) extends Bundle {
  val flush        = Input(Bool())
  val flushGranted = Input(Bool())
  val push         = Input(Bool())
  val pushSkip     = Input(UInt(3.W))
  val pop          = Input(Bool())

  val front = Output(new FetchMeta)
  val count = Output(UInt(3.W))
}

/** Four-entry FIFO tracking skipping and stale state of in-flight fetch packets. */
class FetchMetaQueue(implicit p: HamshotParameter) extends Module {
  val io = IO(new FetchMetaQueueIO)

  private val cacheOn = p.L1Cache.I.Enabled

  private val metaEntries =
    RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new FetchMeta))))
  private val metaHead  = RegInit(0.U(2.W))
  private val metaTail  = RegInit(0.U(2.W))
  private val metaCount = RegInit(0.U(3.W))

  io.front := metaEntries(metaHead)
  io.count := metaCount

  if (cacheOn) {
    when(io.flushGranted) {
      metaHead  := 0.U
      metaTail  := Mux(io.push, 1.U(2.W), 0.U)
      metaCount := Mux(io.push, 1.U(3.W), 0.U)
      for (i <- 0 until 4) {
        metaEntries(i).stale := true.B
      }
      when(io.push) {
        metaEntries(0).stale := false.B
        metaEntries(0).skip  := io.pushSkip
      }
    }.otherwise {
      when(io.push) {
        metaTail := (metaTail + 1.U)(1, 0)
      }
      when(io.pop) {
        metaHead := (metaHead + 1.U)(1, 0)
      }
      metaCount := metaCount - io.pop.asUInt + io.push.asUInt
      for (i <- 0 until 4) {
        when(io.flush) {
          metaEntries(i).stale := true.B
        }
        when(io.push && metaTail === i.U) {
          metaEntries(i).stale := false.B
          metaEntries(i).skip  := io.pushSkip
        }
      }
    }
  } else {
    when(io.push) {
      metaTail := (metaTail + 1.U)(1, 0)
    }
    when(io.pop) {
      metaHead := (metaHead + 1.U)(1, 0)
    }
    metaCount := metaCount - io.pop.asUInt + io.push.asUInt
    for (i <- 0 until 4) {
      when(io.flush) {
        metaEntries(i).stale := true.B
      }
      when(io.push && metaTail === i.U) {
        metaEntries(i).stale := false.B
        metaEntries(i).skip  := io.pushSkip
      }
    }
  }
}
