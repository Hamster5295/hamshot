package hamshot

import circt.stage.ChiselStage

object Cli {
  def main(args: Array[String]): Unit = {
    var targetDir = "."
    var dualIssue = true

    val iterator = args.iterator
    while (iterator.hasNext) {
      iterator.next() match {
        case "--target-dir" if iterator.hasNext =>
          targetDir = iterator.next()
        case "--single-issue" =>
          dualIssue = false
        case other =>
          sys.error(s"Unknown argument: $other")
      }
    }

    implicit val p: HamshotParameter = HamshotParameter(dualIssue = dualIssue)

    ChiselStage.emitSystemVerilogFile(
      new Hamshot(),
      Array("--target-dir", targetDir),
      firtoolOpts = Array("--lowering-options=disallowLocalVariables"),
    )
  }
}
