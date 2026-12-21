package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class PmaIO extends Bundle {
  val iAddr      = Input(UInt(32.W))
  val iExec      = Output(Bool())
  val iCacheable = Output(Bool())

  val dAddr      = Input(UInt(32.W))
  val dWrite     = Input(Bool())
  val dAllowed   = Output(Bool())
  val dCacheable = Output(Bool())

  val pAddr    = Input(UInt(32.W))
  val pWrite   = Input(Bool())
  val pAllowed = Output(Bool())
}

/**
  * Static physical-memory-attribute lookup. Regions come from
  * HamshotParameters.Pma and are decoded combinationally; unmatched addresses
  * always fault.
  */
class Pma(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new PmaIO)

  private def matches(addr: UInt): Vec[Bool] =
    VecInit(p.Pma.map { region =>
      // Regions are naturally aligned power-of-two windows, so a match is a
      // single upper-bit prefix comparison.
      val shift = region.SizeValue.bitLength - 1
      val base  = (region.BaseValue >> shift).U((32 - shift).W)
      addr(31, shift) === base
    })

  private val iMatches = matches(io.iAddr)
  private val dMatches = matches(io.dAddr)
  private val pMatches = matches(io.pAddr)

  io.iExec := (iMatches zip p.Pma)
    .map { case (m, r) => m && r.Execute.B }
    .reduceOption(_ || _)
    .getOrElse(false.B)
  io.iCacheable := (iMatches zip p.Pma)
    .map { case (m, r) => m && r.Execute.B && r.Cacheable.B }
    .reduceOption(_ || _)
    .getOrElse(false.B)

  io.dAllowed := (dMatches zip p.Pma)
    .map { case (m, r) =>
      m && Mux(io.dWrite, r.Write.B, r.Read.B)
    }
    .reduceOption(_ || _)
    .getOrElse(false.B)
  io.dCacheable := (dMatches zip p.Pma)
    .map { case (m, r) => m && r.Cacheable.B }
    .reduceOption(_ || _)
    .getOrElse(false.B)

  io.pAllowed := (pMatches zip p.Pma)
    .map { case (m, r) => m && Mux(io.pWrite, r.Write.B, r.Read.B) }
    .reduceOption(_ || _)
    .getOrElse(false.B)
}
