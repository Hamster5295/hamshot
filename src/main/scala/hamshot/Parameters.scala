package hamshot

import chisel3.util.log2Ceil

case class FpuParameters(
    val MulStages: Int = 2,
)

case class HamshotParameter(
    val Sim:         Boolean = false,
    val XLEN:        Int = 32,
    val AddrWidth:   Int = 32,
    val ResetVector: String = "x80000000",

    // ISA extensions
    val ExtF: Boolean = false,

    // Branch predictor
    val Branch: BranchParameters = BranchParameters(),

    // Floating-point unit
    val Fpu: FpuParameters = FpuParameters(),

    // Firtool options
    val FirOpts: List[String] = List(),
) {
  require(XLEN == 32, "XLEN is limited to 32")
  require(AddrWidth == 32, "AddrWidth is limited to 32")

  val ResetValue: BigInt =
    BigInt(ResetVector.stripPrefix("0x").stripPrefix("x"), 16)

  val XRegAddrWidth: Int = log2Ceil(XLEN)

  require(
    ResetValue >= 0 && ResetValue < (BigInt(1) << XLEN),
    "ResetVector out of range",
  )
  require((ResetValue & 1) == 0, "ResetVector must be 2-byte aligned")
}

case class TargetBufferParameters(
    val Depth: Int = 512,
) {
  require(
    Depth >= 2 && (Depth & (Depth - 1)) == 0,
    "BTB depth must be a power of 2",
  )
  require(log2Ceil(Depth) + 2 < 32, "BTB depth is too large")

  val IndexWidth: Int = log2Ceil(Depth)
  val TagWidth:   Int = 32 - IndexWidth - 2
}

case class GshareParameters(
    val Depth:       Int = 2048,
    val RecordWidth: Int = 2,
) {
  require(
    Depth >= 2 && (Depth & (Depth - 1)) == 0,
    "History table depth must be a power of 2",
  )
  require(RecordWidth >= 2, "History table record width must be at least 2")
  require(log2Ceil(Depth) + 2 < 32, "History table depth is too large")

  val GhrWidth: Int = log2Ceil(Depth)
}

case class RetAddrStackParameters(
    val Depth: Int = 32,
) {
  require(
    Depth >= 2 && (Depth & (Depth - 1)) == 0,
    "RAS depth must be a power of 2",
  )

  val IndexWidth: Int = log2Ceil(Depth)
  val PtrWidth:   Int = IndexWidth + 1
}

case class BranchParameters(
    val Enabled:      Boolean = true,
    val TargetBuf:    TargetBufferParameters = TargetBufferParameters(),
    val Gshare:       GshareParameters = GshareParameters(),
    val RetAddrStack: RetAddrStackParameters = RetAddrStackParameters(),
)
