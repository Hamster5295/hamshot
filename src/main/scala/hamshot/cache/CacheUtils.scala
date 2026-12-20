package hamshot.cache

import chisel3._
import chisel3.util._

/** Shared address decomposition and data-array indexing for cache modules. */
final class CacheGeometry(
    offW:        Int,
    idxW:        Int,
    wordW:       Int,
    ways:        Int,
    lineEntries: Int,
) {
  def setOf(addr: UInt): UInt =
    addr(offW + idxW - 1, offW)

  def tagOf(addr: UInt): UInt =
    addr(31, offW + idxW)

  def wordOf(addr: UInt): UInt =
    if (lineEntries > 1) (addr >> 2)(wordW - 1, 0) else 0.U(wordW.W)

  def qwordOf(addr: UInt): UInt =
    if (lineEntries > 1) (addr >> 3)(wordW - 1, 0) else 0.U(wordW.W)

  def lineAddrOf(addr: UInt): UInt =
    Cat(addr(31, offW), 0.U(offW.W))

  def dataAddr(set: UInt, word: UInt): UInt = {
    require(ways == 1)
    if (lineEntries > 1) Cat(set, word) else set
  }

  def dataAddr(set: UInt, way: UInt, word: UInt): UInt = {
    val withWay = if (ways > 1) Cat(set, way) else set
    if (lineEntries > 1) Cat(withWay, word) else withWay
  }
}
