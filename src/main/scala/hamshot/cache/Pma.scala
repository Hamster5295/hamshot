package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class PmaIO extends Bundle {
  val iAddr      = Input(UInt(32.W))
  val iExec      = Output(Bool())
  val iCacheable = Output(Bool())

  val dAddr      = Input(UInt(32.W))
  val dWrite     = Input(Bool())
  val dAllowed   = Output(Bool())
  val dCacheable = Output(Bool())
}

/**
  * Static physical-memory-attribute lookup. Regions come from
  * HamshotParameter.Pma and are decoded combinationally; unmatched addresses
  * always fault.
  */
class Pma(implicit p: HamshotParameter) extends Module {
  val io = IO(new PmaIO)

  private def matches(addr: UInt): Vec[Bool] = {
    val extended = Cat(0.U(1.W), addr)
    VecInit(p.Pma.map { region =>
      val base = region.BaseValue.U(33.W)
      val end  = (region.BaseValue + region.SizeValue).U(33.W)
      extended >= base && extended < end
    })
  }

  private val iMatches = matches(io.iAddr)
  private val dMatches = matches(io.dAddr)

  io.iExec := (iMatches zip p.Pma)
    .map { case (m, r) => m && r.Execute.B }
    .reduceOption(_ || _)
    .getOrElse(false.B)
  io.iCacheable := (iMatches zip p.Pma)
    .map { case (m, r) => m && r.Cacheable.B }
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
}
