package hamshot

import circt.stage.ChiselStage

object Cli {
  def main(args: Array[String]): Unit = {
    var targetDir = "."
    var sim       = false

    val iterator = args.iterator
    while (iterator.hasNext) {
      iterator.next() match {
        case "--target-dir" if iterator.hasNext =>
          targetDir = iterator.next()
        case "--sim" =>
          sim = true
        case other =>
          sys.error(s"Unknown argument: $other")
      }
    }

    implicit val p: HamshotParameter = HamshotParameter(Sim = sim)

    ChiselStage.emitSystemVerilogFile(
      new Hamshot(),
      Array("--target-dir", targetDir),
      firtoolOpts = Array("--lowering-options=disallowLocalVariables"),
    )
  }
}
