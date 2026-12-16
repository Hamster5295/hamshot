package hamshot

case class HamshotParameter(
    val Sim:         Boolean = false,
    val XLEN:        Int = 32,
    val AddrWidth:   Int = 32,
    val ResetVector: String = "x80000000",
) {
  require(XLEN == 32, "XLEN is limited to 32")
  require(AddrWidth == 32, "AddrWidth is limited to 32")

  val ResetValue: BigInt =
    BigInt(ResetVector.stripPrefix("0x").stripPrefix("x"), 16)
}
