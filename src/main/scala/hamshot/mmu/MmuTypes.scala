package hamshot.mmu

import chisel3._
import chisel3.util._

/** Cached leaf permission bits stored in the unified TLB. */
class TlbFlags extends Bundle {
  val r = Bool()
  val w = Bool()
  val x = Bool()
  val u = Bool()
  val g = Bool()
  val d = Bool()
}

class TlbLookup extends Bundle {
  val hit       = Bool()
  val superpage = Bool()
  val flags     = new TlbFlags
  val ppn       = UInt(20.W)
}

class TlbLookupReq extends Bundle {
  val va   = UInt(32.W)
  val asid = UInt(9.W)
}

class TlbFill extends Bundle {
  val va        = UInt(32.W)
  val ppn       = UInt(20.W)
  val flags     = new TlbFlags
  val asid      = UInt(9.W)
  val superpage = Bool()
}

class PtwRequest extends Bundle {
  val va      = UInt(32.W)
  val priv    = UInt(2.W)
  val sum     = Bool()
  val mxr     = Bool()
  val isWrite = Bool()
  val isFetch = Bool()
  val asid    = UInt(9.W)
  val rootPpn = UInt(20.W)
  val tag     = UInt(4.W)
}

class PtwResult extends Bundle {
  val success   = Bool()
  val pageFault = Bool()
  val phys      = UInt(32.W)
  val fill      = new TlbFill
  val isFetch   = Bool()
  val tag       = UInt(4.W)
}
