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

  private val tlbEntries = 8
  private val tlbIdxW    = log2Ceil(tlbEntries)
  private val tlbVpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbPpn     = Reg(Vec(tlbEntries, UInt(20.W)))
  private val tlbFlags   = Reg(Vec(tlbEntries, new TlbFlags))
  private val tlbAsid    = Reg(Vec(tlbEntries, UInt(9.W)))
  private val tlbSuper   = Reg(Vec(tlbEntries, Bool()))
  private val tlbValid   = RegInit(0.U(tlbEntries.W))
  private val tlbRepl    = RegInit(0.U(tlbIdxW.W))

  private def lookup(req: TlbLookupReq): TlbLookup = {
    val res  = Wire(new TlbLookup)
    val vpn  = req.va(31, 12)
    val hits = VecInit((0 until tlbEntries).map { i =>
      val vpnHit = Mux(
        tlbSuper(i),
        tlbVpn(i)(19, 10) === vpn(19, 10),
        tlbVpn(i) === vpn,
      )
      tlbValid(i) && vpnHit && (tlbFlags(i).g || tlbAsid(i) === req.asid)
    })
    val idx = PriorityEncoder(hits.asUInt)
    res.hit       := hits.asUInt.orR
    res.superpage := tlbSuper(idx)
    res.flags     := tlbFlags(idx)
    res.ppn       := tlbPpn(idx)
    res
  }

  io.fetchResult := lookup(io.lookupFetch)
  io.dataResult  := lookup(io.lookupData)

  // Fill matching and replacement.
  val fill      = io.fill.bits
  val fillMatch = VecInit((0 until tlbEntries).map { i =>
    val vpnMatch = Mux(
      fill.superpage,
      tlbVpn(i)(19, 10) === fill.va(31, 22),
      tlbVpn(i) === fill.va(31, 12),
    )
    val asidMatch = Mux(
      tlbFlags(i).g || fill.flags.g,
      tlbFlags(i).g && fill.flags.g,
      tlbAsid(i) === fill.asid,
    )
    tlbValid(i) && tlbSuper(i) === fill.superpage && vpnMatch && asidMatch
  })
  val fillExisting = fillMatch.asUInt.orR
  val fillIdx = Mux(fillExisting, PriorityEncoder(fillMatch.asUInt), tlbRepl)

  // Selective SFENCE.VMA invalidation.
  val sfenceClear = VecInit((0 until tlbEntries).map { i =>
    val vaHit = io.sfence.bits.va === 0.U || Mux(
      tlbSuper(i),
      tlbVpn(i)(19, 10) === io.sfence.bits.va(31, 22),
      tlbVpn(i) === io.sfence.bits.va(31, 12),
    )
    val asidHit = io.sfence.bits.asid === 0.U ||
      (!tlbFlags(i).g && tlbAsid(i) === io.sfence.bits.asid)
    tlbValid(i) && vaHit && asidHit
  }).asUInt

  when(io.sfence.valid) {
    tlbValid := tlbValid & ~sfenceClear
    tlbRepl  := 0.U
  }.elsewhen(io.fill.valid) {
    tlbVpn(fillIdx)   := fill.va(31, 12)
    tlbPpn(fillIdx)   := fill.ppn
    tlbFlags(fillIdx) := fill.flags
    tlbAsid(fillIdx)  := fill.asid
    tlbSuper(fillIdx) := fill.superpage
    tlbValid          := tlbValid | (1.U(tlbEntries.W) << fillIdx)
    tlbRepl           := Mux(fillExisting, tlbRepl, tlbRepl + 1.U)
  }
}
