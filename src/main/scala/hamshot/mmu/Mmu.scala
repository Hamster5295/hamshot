package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.FetchPort
import hamshot.HamshotParameters
import hamshot.core.MmuCsrContext
import hamshot.core.SfenceEvent

/**
  * Shared Sv32 MMU for the fetch and data ports.
  *
  * Bare translations and TLB hits are forwarded combinationally, preserving the
  * core's original request throughput and M-mode timing. A TLB miss or a
  * permission fault is accepted into a single pending slot; the shared page
  * table walker then fills the TLB or returns a page/access fault. Pending
  * fault responses wait until older memory responses have drained so response
  * order is preserved on both ports. The walker reads page tables through a
  * separate physical PTW port; software is expected to execute sfence.vma
  * (or the core's satp write maintenance flush) after modifying page tables.
  */
class MmuIO(implicit p: HamshotParameters[_]) extends Bundle {
  val imem     = Flipped(new FetchPort)
  val imemPhys = new FetchPort
  val dmem     = Flipped(new DataPort)
  val dmemPhys = new DataPort
  val ptw      = new DataPort

  val csr        = Input(new MmuCsrContext)
  val sfence     = Input(Valid(new SfenceEvent))
  val walkAbort  = Input(Bool())
  val fetchFlush = Input(Bool())
}

class Mmu(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new MmuIO)

  private val tlb       = Module(new MmuTlb)
  private val walker    = Module(new PageTableWalker)
  private val fetchUnit = Module(new MmuFetchUnit)
  private val dataUnit  = Module(new MmuDataUnit)

  io.imem <> fetchUnit.io.imem
  io.imemPhys <> fetchUnit.io.imemPhys
  io.dmem <> dataUnit.io.dmem
  io.dmemPhys <> dataUnit.io.dmemPhys
  io.ptw <> walker.io.ptw

  fetchUnit.io.csr        := io.csr
  fetchUnit.io.fetchFlush := io.fetchFlush
  dataUnit.io.csr         := io.csr

  tlb.io.lookupFetch     := fetchUnit.io.tlbLookup
  fetchUnit.io.tlbResult := tlb.io.fetchResult
  tlb.io.lookupData      := dataUnit.io.tlbLookup
  dataUnit.io.tlbResult  := tlb.io.dataResult
  tlb.io.sfence          := io.sfence

  walker.io.sfence     := io.sfence
  walker.io.walkAbort  := io.walkAbort
  walker.io.fetchFlush := io.fetchFlush

  // Data requests take priority over fetch requests when the walker becomes idle.
  walker.io.start.valid :=
    dataUnit.io.walkReq.valid || fetchUnit.io.walkReq.valid
  walker.io.start.bits :=
    Mux(
      dataUnit.io.walkReq.valid,
      dataUnit.io.walkReq.bits,
      fetchUnit.io.walkReq.bits,
    )

  tlb.io.fill.valid :=
    walker.io.result.valid && walker.io.result.bits.success
  tlb.io.fill.bits := walker.io.result.bits.fill

  fetchUnit.io.walkDone.valid :=
    walker.io.result.valid && walker.io.result.bits.isFetch
  fetchUnit.io.walkDone.bits := walker.io.result.bits
  dataUnit.io.walkDone.valid :=
    walker.io.result.valid && !walker.io.result.bits.isFetch
  dataUnit.io.walkDone.bits := walker.io.result.bits
}
