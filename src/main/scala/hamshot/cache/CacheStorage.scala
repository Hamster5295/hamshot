package hamshot.cache

import chisel3._
import chisel3.util._

class CacheTagArrayIO(
    val sets:      Int,
    val ways:      Int,
    val tagBits:   Int,
    val withDirty: Boolean,
) extends Bundle {
  private val setW = log2Ceil(sets)
  private val wayW = math.max(1, log2Ceil(ways))

  val mainReadSet = Input(UInt(setW.W))
  val mainTags    = Output(Vec(ways, UInt(tagBits.W)))
  val mainVals    = Output(Vec(ways, Bool()))
  val mainDirts   = Output(Vec(ways, Bool()))

  val snoopReadSet = Input(UInt(setW.W))
  val snoopTags    = Output(Vec(ways, UInt(tagBits.W)))
  val snoopVals    = Output(Vec(ways, Bool()))

  val extraReadSet = Input(UInt(setW.W))
  val extraTags    = Output(Vec(ways, UInt(tagBits.W)))
  val extraVals    = Output(Vec(ways, Bool()))

  val tagWrEn   = Input(Bool())
  val tagWrSet  = Input(UInt(setW.W))
  val tagWrWay  = Input(UInt(wayW.W))
  val tagWrData = Input(UInt(tagBits.W))

  val validWrEn   = Input(Vec(ways, Bool()))
  val validWrAddr = Input(Vec(ways, UInt(setW.W)))
  val validWrData = Input(Vec(ways, Bool()))

  val dirtyWrEn   = Input(Vec(ways, Bool()))
  val dirtyWrAddr = Input(Vec(ways, UInt(setW.W)))
  val dirtyWrData = Input(Vec(ways, Bool()))
}

/**
  * Reusable cache tag/valid/dirty metadata storage for L1 caches.
  *
  * Tags and flags use asynchronous-read `Mem` arrays for zero-cycle lookup.
  * Multiple read ports are provided for demand lookup, snoop lookup and the
  * data cache's pending invalidation lookup.
  */
class CacheTagArray(
    val sets:      Int,
    val ways:      Int,
    val tagBits:   Int,
    val withDirty: Boolean,
) extends Module {
  val io = IO(new CacheTagArrayIO(sets, ways, tagBits, withDirty))

  private val tagMem   = Seq.fill(ways)(Mem(sets, UInt(tagBits.W)))
  private val validMem = Seq.fill(ways)(Mem(sets, Bool()))
  private val dirtyMem =
    if (withDirty) Some(Seq.fill(ways)(Mem(sets, Bool()))) else None

  for (w <- 0 until ways) {
    io.mainTags(w)  := tagMem(w)(io.mainReadSet)
    io.mainVals(w)  := validMem(w)(io.mainReadSet)
    io.mainDirts(w) :=
      (if (withDirty) dirtyMem.get(w)(io.mainReadSet) else false.B)

    io.snoopTags(w) := tagMem(w)(io.snoopReadSet)
    io.snoopVals(w) := validMem(w)(io.snoopReadSet)

    io.extraTags(w) := tagMem(w)(io.extraReadSet)
    io.extraVals(w) := validMem(w)(io.extraReadSet)
  }

  when(io.tagWrEn) {
    for (w <- 0 until ways) {
      when(io.tagWrWay === w.U) {
        tagMem(w).write(io.tagWrSet, io.tagWrData)
      }
    }
  }
  for (w <- 0 until ways) {
    when(io.validWrEn(w)) {
      validMem(w).write(io.validWrAddr(w), io.validWrData(w))
    }
    if (withDirty) {
      when(io.dirtyWrEn(w)) {
        dirtyMem.get(w).write(io.dirtyWrAddr(w), io.dirtyWrData(w))
      }
    }
  }
}

class CacheDataArrayIO(entries: Int, dataWidth: Int) extends Bundle {
  private val addrW = log2Ceil(entries)

  val rdAddr = Input(UInt(addrW.W))
  val rdEn   = Input(Bool())
  val rdData = Output(UInt(dataWidth.W))

  val wrEn   = Input(Bool())
  val wrAddr = Input(UInt(addrW.W))
  val wrData = Input(UInt(dataWidth.W))
}

/** Reusable single-read, single-write synchronous cache data array. */
class CacheDataArray(entries: Int, dataWidth: Int) extends Module {
  val io = IO(new CacheDataArrayIO(entries, dataWidth))

  private val mem = SyncReadMem(entries, UInt(dataWidth.W))
  io.rdData := mem.read(io.rdAddr, io.rdEn)
  when(io.wrEn) {
    mem.write(io.wrAddr, io.wrData)
  }
}
