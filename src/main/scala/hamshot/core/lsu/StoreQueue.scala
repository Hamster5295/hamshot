package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.core.rob.HeadStoreView
import hamshot.core.rob.RobConfig

class StoreQueueEntry extends Bundle {
  val idx   = UInt(RobConfig.IdxWidth.W)
  val store = new HeadStoreView
}

class StoreWrite extends Bundle {
  val data = UInt(32.W)
  val strb = UInt(4.W)
}

class StoreQueueIO extends Bundle {
  // Dispatch reserves slots from the space visible before this cycle's pop.
  val allocStore = Input(Vec(2, Bool()))
  val tail       = Input(UInt(RobConfig.IdxWidth.W))
  val storeSpace = Output(UInt(3.W))

  // One shared execution lane: combinational load lookup or aligned store fill.
  val reqIdx   = Input(UInt(RobConfig.IdxWidth.W))
  val wordAddr = Input(UInt(32.W))
  val write    = Flipped(Valid(new StoreWrite))
  val fwdData  = Output(UInt(32.W))
  val fwdMask  = Output(UInt(4.W))

  val head        = Input(UInt(RobConfig.IdxWidth.W))
  val headStore   = Output(new HeadStoreView)
  val retire      = Input(Bool())
  val trapValid   = Input(Bool())
  val branchFlush = Flipped(Valid(UInt(RobConfig.IdxWidth.W)))
}

/** Packed in dispatch order. Only a successful head response removes a store;
  * redirects truncate a suffix and traps discard all reservations.
  */
class StoreQueue(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new StoreQueueIO)

  val depth   = 4
  val count   = RegInit(0.U(log2Ceil(depth + 1).W))
  val entries = Reg(Vec(depth, new StoreQueueEntry))
  io.storeSpace      := depth.U - count
  io.headStore       := entries(0).store
  io.headStore.ready := count =/= 0.U && entries(0).idx === io.head &&
    entries(0).store.ready

  // Subtraction wraps at the ROB index width, including across slot zero.
  val reqAge    = io.reqIdx - io.head
  val branchAge = io.branchFlush.bits - io.head
  val survives  = Wire(Vec(depth, Bool()))
  val filled    = WireDefault(entries)
  val bytes     = WireDefault(VecInit(Seq.fill(4)(0.U(8.W))))
  val mask      = WireDefault(VecInit(Seq.fill(4)(false.B)))
  val hits      = Wire(Vec(depth, Bool()))
  for (i <- 0 until depth) {
    val entry = entries(i)
    val live  = i.U < count
    val age   = entry.idx - io.head
    survives(i) := live && age <= branchAge

    // Fill by ROB tag before shifting, even if an older store retires or
    // a younger branch redirects in this cycle.
    when(io.write.valid && live && entry.idx === io.reqIdx) {
      filled(i).store.ready      := true.B
      filled(i).store.targetAddr := io.wordAddr
      filled(i).store.result     := io.write.bits.data
      filled(i).store.stStrb     := io.write.bits.strb
    }

    // The EXU holds loads behind unresolved older stores. Both addresses are
    // word aligned, so the low two bits need not be compared.
    val sameWord = !(entry.store.targetAddr(31, 2) ^ io.wordAddr(31, 2)).orR
    hits(i) := live && entry.store.ready && age < reqAge && sameWord
  }
  // Later matching entries override earlier ones independently for each
  // byte lane; the reduction tree keeps forwarding off a linear mux chain.
  for (b <- 0 until 4) {
    val h = Wire(Vec(depth, Bool()))
    for (i <- 0 until depth) {
      h(i) := hits(i) && entries(i).store.stStrb(b)
    }
    mask(b) := h.asUInt.orR
    def byteAt(i: Int) = entries(i).store.result(8 * b + 7, 8 * b)
    val hiValid        = h(3) || h(2)
    val hiData         = Mux(h(3), byteAt(3), byteAt(2))
    val loData         = Mux(h(1), byteAt(1), byteAt(0))
    bytes(b) := Mux(hiValid, hiData, loData)
  }
  io.fwdData := bytes.asUInt
  io.fwdMask := mask.asUInt

  entries := filled
  when(io.trapValid) {
    count := 0.U
  }.elsewhen(io.branchFlush.valid) {
    count := PopCount(survives)
  }.otherwise {
    val kept  = count - io.retire.asUInt
    val added = PopCount(io.allocStore)
    if (p.Sim) assert(added <= io.storeSpace)
    count := kept + added
    when(io.retire) {
      if (p.Sim) assert(io.headStore.ready)
      for (i <- 0 until depth - 1) {
        entries(i) := filled(i + 1)
      }
    }
    for (lane <- 0 until 2) {
      val pos = if (lane == 0) kept else kept + io.allocStore(0).asUInt
      when(io.allocStore(lane)) {
        val slot = entries(pos(log2Ceil(depth) - 1, 0))
        slot.idx         := io.tail + lane.U
        slot.store.ready := false.B
      }
    }
  }
}
