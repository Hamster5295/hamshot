package hamshot

import chisel3.util.log2Ceil

case class FpuParameters(
    val MulStages: Int = 2,
)

case class HamshotParameter(
    val Sim:         Boolean = false,
    val Fpga:        Boolean = false,
    val IssueDepth:  Int = 8,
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
  require(IssueDepth >= 4 && IssueDepth <= 16)

  // Unified rename namespace. p0 is immutable, including for the initial
  // mappings of all architectural registers. f0 may acquire a nonzero mapping.
  val ArchWidth = if (ExtF) 6 else 5
  val PhysCount = if (ExtF) 96 else if (Fpga) 64 else 48
  val PhysWidth = log2Ceil(PhysCount)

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
    val Depth: Int = 64,
) {
  require(
    Depth >= 2 && (Depth & (Depth - 1)) == 0,
    "BTB depth must be a power of 2",
  )
  require(log2Ceil(Depth) + 1 < 32, "BTB depth is too large")

  val IndexWidth: Int = log2Ceil(Depth)
  val TagWidth:   Int = 32 - IndexWidth - 1
}

case class GshareParameters(
    val Depth:       Int = 512,
    val RecordWidth: Int = 2,
    val GhrWidth:    Int = 32,
) {
  require(
    Depth >= 2 && (Depth & (Depth - 1)) == 0,
    "History table depth must be a power of 2",
  )
  require(RecordWidth >= 2, "History table record width must be at least 2")
  require(GhrWidth >= 1 && GhrWidth <= 32, "History width is out of range")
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
    val TageDepth:    Int = 256,
    val TargetBuf:    TargetBufferParameters = TargetBufferParameters(),
    val Gshare:       GshareParameters = GshareParameters(),
    val RetAddrStack: RetAddrStackParameters = RetAddrStackParameters(),
) {
  require(TageDepth >= 16 && TageDepth <= 1024 &&
    (TageDepth & (TageDepth - 1)) == 0)
}
