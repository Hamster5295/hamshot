package hamshot

case class HamshotParameter(
    xlen:        Int = 32,
    addrWidth:   Int = 32,
    resetVector: BigInt = BigInt("80000000", 16),
    dualIssue:   Boolean = true,
)
