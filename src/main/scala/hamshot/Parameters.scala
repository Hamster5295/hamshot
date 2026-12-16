package hamshot

case class HamshotParameter(
    val Sim:         Boolean = false,
    val XLEN:        Int = 32,
    val AddrWidth:   Int = 32,
    val ResetVector: BigInt = BigInt("80000000", 16),
) {
  require(XLEN == 32, "XLEN is limited to 32")
  require(AddrWidth == 32, "AddrWidth is limited to 32")
}
