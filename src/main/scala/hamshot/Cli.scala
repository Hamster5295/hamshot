package hamshot

import circt.stage.ChiselStage

object Cli {
  def main(args: Array[String]): Unit = {
    var targetDir = "."

    val iterator = args.iterator
    while (iterator.hasNext) {
      iterator.next() match {
        case "--target-dir" if iterator.hasNext =>
          targetDir = iterator.next()
        case other =>
          sys.error(s"Unknown argument: $other")
      }
    }

    implicit val p: HamshotParameter = HamshotParameter()

    ChiselStage.emitSystemVerilogFile(
      new Hamshot(),
      Array("--target-dir", targetDir),
      firtoolOpts = Array("--lowering-options=disallowLocalVariables"),
    )
  }
}
