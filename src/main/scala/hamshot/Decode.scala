package hamshot

import chisel3._

class DecodeResult extends Bundle {
  val valid     = Bool()
  val regWrite  = Bool()
  val memRead   = Bool()
  val memWrite  = Bool()
  val trap      = Bool()
  val rd        = UInt(5.W)
  val result    = UInt(32.W)
  val nextPc    = UInt(32.W)
  val addr      = UInt(32.W)
  val storeData = UInt(32.W)
  val storeStrb = UInt(4.W)
}
