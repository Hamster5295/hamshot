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

/** Packing helpers for the packed tag/valid/dirty cache metadata word. */
object CacheTagWord {
  def wayStride(tagBits: Int): Int = tagBits + 2

  def width(ways: Int, tagBits: Int): Int = ways * wayStride(tagBits)

  def pack(
      ways:    Int,
      tagBits: Int,
      tags:    Seq[UInt],
      vals:    Seq[Bool],
      dirts:   Seq[Bool],
  ): UInt = {
    val segs = (0 until ways).map(w => Cat(dirts(w), vals(w), tags(w)))
    segs.reverse.reduce((hi, lo) => Cat(hi, lo))
  }

  def tags(word: UInt, ways: Int, tagBits: Int): Vec[UInt] = {
    val s = wayStride(tagBits)
    VecInit((0 until ways).map(w => word(w * s + tagBits - 1, w * s)))
  }

  def vals(word: UInt, ways: Int, tagBits: Int): Vec[Bool] = {
    val s = wayStride(tagBits)
    VecInit((0 until ways).map(w => word(w * s + tagBits)))
  }

  def dirts(word: UInt, ways: Int, tagBits: Int): Vec[Bool] = {
    val s = wayStride(tagBits)
    VecInit((0 until ways).map(w => word(w * s + tagBits + 1)))
  }

  def wayMask(
      ways:         Int,
      tagBits:      Int,
      way:          Int,
      includeTag:   Boolean = true,
      includeValid: Boolean = true,
      includeDirty: Boolean = true,
  ): UInt = {
    val s = wayStride(tagBits)
    var m = BigInt(0)
    if (includeTag) {
      m |= ((BigInt(1) << tagBits) - 1) << (way * s)
    }
    if (includeValid) {
      m |= BigInt(1) << (way * s + tagBits)
    }
    if (includeDirty) {
      m |= BigInt(1) << (way * s + tagBits + 1)
    }
    m.U(width(ways, tagBits).W)
  }

  def allValidMask(ways: Int, tagBits: Int): UInt = {
    val s = wayStride(tagBits)
    var m = BigInt(0)
    for (w <- 0 until ways) {
      m |= BigInt(1) << (w * s + tagBits)
    }
    m.U(width(ways, tagBits).W)
  }

  def merge(oldWord: UInt, newWord: UInt, mask: UInt): UInt =
    (oldWord & ~mask) | (newWord & mask)
}

class CacheTagArraySramIO(
    val sets:    Int,
    val ways:    Int,
    val tagBits: Int,
) extends Bundle {
  private val setW  = log2Ceil(sets)
  private val wordW = CacheTagWord.width(ways, tagBits)

  val rdEn   = Input(Bool())
  val rdSet  = Input(UInt(setW.W))
  val rdWord = Output(UInt(wordW.W))

  val wrEn   = Input(Bool())
  val wrSet  = Input(UInt(setW.W))
  val wrWord = Input(UInt(wordW.W))
  val wrMask = Input(UInt(wordW.W))
}

/**
  * Single-port synchronous tag/valid/dirty storage for ASIC SRAM mapping.
  *
  * The packed word holds both ways. The bit-write mask lets the caches update
  * only one way's fields without a read-modify-write sequence.
  */
class CacheTagArraySram(
    val sets:    Int,
    val ways:    Int,
    val tagBits: Int,
) extends Module {
  require(
    sets == 256 && ways == 2 && tagBits == 19,
    "CacheTagArraySram mapping expects 256 sets, 2 ways and 19 tag bits",
  )
  val io = IO(new CacheTagArraySramIO(sets, ways, tagBits))

  private val wordW = CacheTagWord.width(ways, tagBits)
  private val mem   = SyncReadMem(sets, Vec(wordW, Bool()))
  io.rdWord := mem.read(io.rdSet, io.rdEn).asUInt
  when(io.wrEn) {
    mem.write(io.wrSet, VecInit(io.wrWord.asBools), io.wrMask.asBools)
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
class CacheDataArray(
    entries:      Int,
    dataWidth:    Int,
    useSramBanks: Boolean = false,
) extends Module {
  val io = IO(new CacheDataArrayIO(entries, dataWidth))

  if (!useSramBanks) {
    val mem = SyncReadMem(entries, UInt(dataWidth.W))
    io.rdData := mem.read(io.rdAddr, io.rdEn)
    when(io.wrEn) {
      mem.write(io.wrAddr, io.wrData)
    }
  } else {
    // L1I data array is split into 256-word banks so the ASIC flow can map
    // each bank to the faster 256x42 SRAM macro. The read latency stays one
    // cycle; only the bank-select output mux is added after the macros.
    require(
      entries % 256 == 0,
      "banked data array depth must be a multiple of 256",
    )
    val bankDepth = 256
    val bankCount = entries / bankDepth
    val addrW     = log2Ceil(entries)
    val bankW     = log2Ceil(bankCount)
    val lowW      = log2Ceil(bankDepth)
    val mems = Seq.fill(bankCount)(SyncReadMem(bankDepth, UInt(dataWidth.W)))

    val rdBank      = io.rdAddr(addrW - 1, lowW)
    val rdLow       = io.rdAddr(lowW - 1, 0)
    val rdBankQ     = RegNext(rdBank)
    val rdDataBanks = VecInit((0 until bankCount).map { b =>
      mems(b).read(rdLow, io.rdEn && rdBank === b.U)
    })
    io.rdData := rdDataBanks(rdBankQ)

    val wrBank = io.wrAddr(addrW - 1, lowW)
    val wrLow  = io.wrAddr(lowW - 1, 0)
    for (b <- 0 until bankCount) {
      when(io.wrEn && wrBank === b.U) {
        mems(b).write(wrLow, io.wrData)
      }
    }
  }
}
