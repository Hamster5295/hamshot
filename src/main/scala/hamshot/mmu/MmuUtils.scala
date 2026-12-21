package hamshot.mmu

import chisel3._
import chisel3.util._
import hamshot.isa.Priv

object MmuUtils {
  def tlbPhys(tlb: TlbLookup, va: UInt): UInt = {
    val ppn = Mux(
      tlb.superpage,
      Cat(tlb.ppn(19, 10), va(21, 12)),
      tlb.ppn,
    )
    Cat(ppn, va(11, 0))
  }

  def checkPermBase(
      flags:   TlbFlags,
      ctxPriv: UInt,
      ctxSum:  Bool,
      ctxMxr:  Bool,
      isFetch: Bool,
      isWrite: Bool,
  ): Bool = {
    val userOk = Mux(
      ctxPriv === Priv.U,
      flags.u,
      Mux(
        ctxPriv === Priv.S,
        !flags.u || (ctxSum && !isFetch),
        true.B,
      ),
    )
    val accessOk = Mux(
      isFetch,
      flags.x,
      Mux(isWrite, flags.w, flags.r || (ctxMxr && flags.x)),
    )
    userOk && accessOk
  }

  def checkPerm(
      flags:   TlbFlags,
      ctxPriv: UInt,
      ctxSum:  Bool,
      ctxMxr:  Bool,
      isFetch: Bool,
      isWrite: Bool,
  ): Bool =
    checkPermBase(flags, ctxPriv, ctxSum, ctxMxr, isFetch, isWrite) &&
      (!isWrite || flags.d)
}
