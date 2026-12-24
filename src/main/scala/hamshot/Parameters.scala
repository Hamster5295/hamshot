package hamshot

import chisel3._
import chisel3.util.log2Ceil
import hamshot.biu.AxiMasterIO
import hamshot.biu.SimpleBiuBusIO

case class FpuParameters(
    val MulStages: Int = 2,
)

/** L1 cache geometry and write policy. TagWidth = 0 derives the tag bits from geometry. */
case class CacheParameters(
    val Enabled:       Boolean = true,
    val CapacityBytes: Int = 16384,
    val Ways:          Int = 2,
    val LineBytes:     Int = 32,
    val TagWidth:      Int = 0,
    val WriteThrough:  Boolean = false,
    val WriteAllocate: Boolean = true,
) {
  require(CapacityBytes >= 32, "cache capacity must be at least 32 bytes")
  require(
    LineBytes >= 8 && (LineBytes & (LineBytes - 1)) == 0,
    "cache line size must be a power of two and at least 8 bytes",
  )
  require(
    Ways >= 1 && (Ways & (Ways - 1)) == 0,
    "cache ways must be a power of two",
  )
  require(CapacityBytes % (LineBytes * Ways) == 0, "invalid cache geometry")

  val OffsetWidth:     Int = log2Ceil(LineBytes)
  val Sets:            Int = CapacityBytes / (LineBytes * Ways)
  val IndexWidth:      Int = log2Ceil(Sets)
  val LineWords:       Int = LineBytes / 4
  val LineQwords:      Int = LineBytes / 8
  val DerivedTagWidth: Int = 32 - IndexWidth - OffsetWidth
  require(
    Sets >= 2 && (Sets & (Sets - 1)) == 0,
    "cache set count must be a power of two and at least two",
  )
  require(
    TagWidth == 0 || TagWidth == DerivedTagWidth,
    s"TagWidth must be $DerivedTagWidth for this cache geometry",
  )
  require(LineBytes >= 8, "cache line must hold at least one fetch word")
  require(LineBytes <= 64, "cache line must fit in a 4-bit beat length")

  val TagBits:  Int = DerivedTagWidth
  val WayWidth: Int = math.max(1, log2Ceil(Ways))
  val SetWidth: Int = log2Ceil(Sets)
}

case class L1CacheParameters(
    val I: CacheParameters = CacheParameters(),
    val D: CacheParameters = CacheParameters(),
)

/** Shared L2 cache geometry. Line size must match the coherent L1 line size. */
case class L2CacheParameters(
    val CapacityBytes: Int = 32768,
    val Ways:          Int = 4,
    val LineBytes:     Int = 32,
) {
  require(CapacityBytes >= 64, "L2 cache capacity must be at least 64 bytes")
  require(
    LineBytes >= 8 && (LineBytes & (LineBytes - 1)) == 0,
    "L2 cache line size must be a power of two and at least 8 bytes",
  )
  require(
    Ways >= 1 && (Ways & (Ways - 1)) == 0,
    "L2 cache ways must be a power of two",
  )
  require(CapacityBytes % (LineBytes * Ways) == 0, "invalid L2 cache geometry")
  require(LineBytes <= 64, "L2 cache line must fit in a 4-bit beat length")

  val OffsetWidth: Int = log2Ceil(LineBytes)
  val Sets:        Int = CapacityBytes / (LineBytes * Ways)
  val IndexWidth:  Int = log2Ceil(Sets)
  val LineWords:   Int = LineBytes / 4
  val TagBits:     Int = 32 - IndexWidth - OffsetWidth
  val WayWidth:    Int = math.max(1, log2Ceil(Ways))
  val SetWidth:    Int = log2Ceil(Sets)
  require(
    Sets >= 2 && (Sets & (Sets - 1)) == 0,
    "L2 set count must be a power of two and at least two",
  )
}

/** Static address attributes. Base/Size use hexadecimal strings, e.g. "x80000000". */
case class PmaRegion(
    val Base:      String,
    val Size:      String,
    val Read:      Boolean = true,
    val Write:     Boolean = true,
    val Execute:   Boolean = false,
    val Cacheable: Boolean = false,
) {
  private def parseHex(text: String): BigInt = {
    val trimmed = text.trim
    val raw     =
      if (trimmed.startsWith("0x") || trimmed.startsWith("0X"))
        trimmed.substring(2)
      else if (trimmed.startsWith("x") || trimmed.startsWith("X"))
        trimmed.substring(1)
      else trimmed
    BigInt(raw, 16)
  }

  val BaseValue: BigInt = parseHex(Base)
  val SizeValue: BigInt = parseHex(Size)

  require(
    SizeValue > 0 && SizeValue < (BigInt(1) << 32),
    "PMA region size out of range",
  )
  require(
    BaseValue >= 0 && BaseValue < (BigInt(1) << 32),
    "PMA region base out of range",
  )
  require(
    (BaseValue & (SizeValue - 1)) == 0,
    "PMA region base must be aligned to its size",
  )
  require(
    (SizeValue & (SizeValue - 1)) == 0,
    "PMA region size must be a power of two",
  )
}

object PmaRegion {
  val Defaults: List[PmaRegion] = List(
    PmaRegion("x80000000", "x08000000", Execute = true, Cacheable = true),
    PmaRegion("x00100000", "x00001000", Cacheable = false),
    PmaRegion("x02000000", "x00010000", Cacheable = false),
    PmaRegion("x0c000000", "x00400000", Cacheable = false),
    PmaRegion("x10000000", "x00001000", Cacheable = false),
    PmaRegion("x10001000", "x00001000", Cacheable = false),
    PmaRegion("xf0000000", "x00001000", Cacheable = false),
  )
}

abstract class BiuParameters {
  type ExternalIO <: Data
  def makeExternalIO(): ExternalIO
}

case class SimpleBiuParameters() extends BiuParameters {
  type ExternalIO = SimpleBiuBusIO
  def makeExternalIO(): SimpleBiuBusIO = new SimpleBiuBusIO
}

case class AxiBiuParameters() extends BiuParameters {
  type ExternalIO = AxiMasterIO
  def makeExternalIO(): AxiMasterIO = new AxiMasterIO
}

case class HamshotParameters[P <: BiuParameters](
    val Sim:         Boolean = false,
    val Fpga:        Boolean = false,
    val HartId:      Int = 0,
    val IssueDepth:  Int = 9,
    val XLEN:        Int = 32,
    val AddrWidth:   Int = 32,
    val ResetVector: String = "x80000000",

    // ISA extensions
    val ExtF: Boolean = false,

    // Branch predictor
    val Branch: BranchParameters = BranchParameters(),

    // Floating-point unit
    val Fpu: FpuParameters = FpuParameters(),

    // L1 caches, shared L2 cache and static PMA map
    val L1Cache: L1CacheParameters = L1CacheParameters(),
    val L2Cache: L2CacheParameters = L2CacheParameters(),
    val Pma:     List[PmaRegion] = PmaRegion.Defaults,

    // Firtool options
    val FirOpts: List[String] = List(),

    // Bus interface unit parameters
    val Biu: P,
) {
  require(XLEN == 32, "XLEN is limited to 32")
  require(AddrWidth == 32, "AddrWidth is limited to 32")
  require(IssueDepth >= 4 && IssueDepth <= 16)
  require(HartId >= 0 && HartId < 1024, "HartId out of range")

  // SRAM replacement is the default for ASIC targets. Simulation and FPGA
  // builds keep the inferred memory implementation.
  val UseSram: Boolean = !Sim && !Fpga

  // Unified rename namespace. p0 is immutable, including for the initial
  // mappings of all architectural registers. f0 may acquire a nonzero mapping.
  val ArchWidth = if (ExtF) 6 else 5
  val PhysCount = if (ExtF) 96 else 64
  val PhysWidth = log2Ceil(PhysCount)

  val ResetValue: BigInt =
    BigInt(ResetVector.stripPrefix("0x").stripPrefix("x"), 16)

  val XRegAddrWidth: Int = log2Ceil(XLEN)

  require(
    ResetValue >= 0 && ResetValue < (BigInt(1) << XLEN),
    "ResetVector out of range",
  )
  require((ResetValue & 1) == 0, "ResetVector must be 2-byte aligned")
  for (i <- Pma.indices; j <- 0 until i) {
    val a       = Pma(i)
    val b       = Pma(j)
    val overlap =
      a.BaseValue < b.BaseValue + b.SizeValue &&
        b.BaseValue < a.BaseValue + a.SizeValue
    require(!overlap, "PMA regions must not overlap")
  }
}

case class HamshotConfig(
    val Sim:         Boolean = false,
    val Fpga:        Boolean = false,
    val HartId:      Int = 0,
    val IssueDepth:  Int = 9,
    val XLEN:        Int = 32,
    val AddrWidth:   Int = 32,
    val ResetVector: String = "x80000000",

    // ISA extensions
    val ExtF: Boolean = false,

    // Branch predictor
    val Branch: BranchParameters = BranchParameters(),

    // Floating-point unit
    val Fpu: FpuParameters = FpuParameters(),

    // L1 caches, shared L2 cache and static PMA map
    val L1Cache: L1CacheParameters = L1CacheParameters(),
    val L2Cache: L2CacheParameters = L2CacheParameters(),
    val Pma:     List[PmaRegion] = PmaRegion.Defaults,

    // Bus interface unit: "simple" exposes the internal Decoupled port,
    // "axi" maps it to an AXI4 master.
    val BiuKind: String = "simple",

    // Firtool options
    val FirOpts: List[String] = List(),
) {
  require(
    BiuKind == "simple" || BiuKind == "axi",
    "BiuKind must be \"simple\" or \"axi\"",
  )

  def toParameters[P <: BiuParameters](biu: P): HamshotParameters[P] =
    HamshotParameters(
      Sim = Sim,
      Fpga = Fpga,
      HartId = HartId,
      IssueDepth = IssueDepth,
      XLEN = XLEN,
      AddrWidth = AddrWidth,
      ResetVector = ResetVector,
      ExtF = ExtF,
      Branch = Branch,
      Fpu = Fpu,
      L1Cache = L1Cache,
      L2Cache = L2Cache,
      Pma = Pma,
      FirOpts = FirOpts,
      Biu = biu,
    )

  def toSimple: HamshotParameters[SimpleBiuParameters] =
    toParameters(SimpleBiuParameters())

  def toAxi: HamshotParameters[AxiBiuParameters] =
    toParameters(AxiBiuParameters())
}

case class TargetBufferParameters(
    val Depth: Int = 256,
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
    val TageDepth:    Int = 128,
    val TargetBuf:    TargetBufferParameters = TargetBufferParameters(),
    val Gshare:       GshareParameters = GshareParameters(),
    val RetAddrStack: RetAddrStackParameters = RetAddrStackParameters(),
) {
  require(TageDepth >= 16 && TageDepth <= 1024 &&
    (TageDepth & (TageDepth - 1)) == 0)
}
