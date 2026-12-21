package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.core.SfenceEvent

class MmuTlbIO extends Bundle {
  val lookupFetch = Input(new TlbLookupReq)
  val lookupData  = Input(new TlbLookupReq)
  val fetchResult = Output(new TlbLookup)
  val dataResult  = Output(new TlbLookup)

  val fill   = Input(Valid(new TlbFill))
  val sfence = Input(Valid(new SfenceEvent))
}

/**
  * Unified 8-entry TLB shared by fetch and data translations.
  *
  * Lookups are purely combinational. Fill and selective sfence.vma updates
  * occur on the clock edge, with sfence taking priority over fill.
  */
class MmuTlb extends Module {
  val io = IO(new MmuTlbIO)

  private val entries   = 8
  private val idxW      = log2Ceil(entries)
  private val vpn       = Reg(Vec(entries, UInt(20.W)))
  private val ppn       = Reg(Vec(entries, UInt(20.W)))
  private val flags     = Reg(Vec(entries, new TlbFlags))
  private val asid      = Reg(Vec(entries, UInt(9.W)))
  private val superpage = Reg(Vec(entries, Bool()))
  private val valid     = RegInit(0.U(entries.W))
  private val repl      = RegInit(0.U(idxW.W))

  private def lookup(req: TlbLookupReq): TlbLookup = {
    val res    = Wire(new TlbLookup)
    val reqVpn = req.va(31, 12)
    val hits   = VecInit((0 until entries).map { i =>
      val vpnHit = Mux(
        superpage(i),
        vpn(i)(19, 10) === reqVpn(19, 10),
        vpn(i) === reqVpn,
      )
      valid(i) && vpnHit && (flags(i).g || asid(i) === req.asid)
    })
    val idx = PriorityEncoder(hits.asUInt)
    res.hit       := hits.asUInt.orR
    res.superpage := superpage(idx)
    res.flags     := flags(idx)
    res.ppn       := ppn(idx)
    res
  }

  io.fetchResult := lookup(io.lookupFetch)
  io.dataResult  := lookup(io.lookupData)

  // Fill matching and replacement.
  val fill      = io.fill.bits
  val fillMatch = VecInit((0 until entries).map { i =>
    val vpnMatch = Mux(
      fill.superpage,
      vpn(i)(19, 10) === fill.va(31, 22),
      vpn(i) === fill.va(31, 12),
    )
    val asidMatch = Mux(
      flags(i).g || fill.flags.g,
      flags(i).g && fill.flags.g,
      asid(i) === fill.asid,
    )
    valid(i) && superpage(i) === fill.superpage && vpnMatch && asidMatch
  })
  val fillExisting = fillMatch.asUInt.orR
  val fillIdx      = Mux(fillExisting, PriorityEncoder(fillMatch.asUInt), repl)

  // Selective SFENCE.VMA invalidation.
  val sfenceClear = VecInit((0 until entries).map { i =>
    val vaHit = io.sfence.bits.va === 0.U || Mux(
      superpage(i),
      vpn(i)(19, 10) === io.sfence.bits.va(31, 22),
      vpn(i) === io.sfence.bits.va(31, 12),
    )
    val asidHit = io.sfence.bits.asid === 0.U ||
      (!flags(i).g && asid(i) === io.sfence.bits.asid)
    valid(i) && vaHit && asidHit
  }).asUInt

  when(io.sfence.valid) {
    valid := valid & ~sfenceClear
    repl  := 0.U
  }.elsewhen(io.fill.valid) {
    vpn(fillIdx)       := fill.va(31, 12)
    ppn(fillIdx)       := fill.ppn
    flags(fillIdx)     := fill.flags
    asid(fillIdx)      := fill.asid
    superpage(fillIdx) := fill.superpage
    valid              := valid | (1.U(entries.W) << fillIdx)
    repl               := Mux(fillExisting, repl, repl + 1.U)
  }
}
