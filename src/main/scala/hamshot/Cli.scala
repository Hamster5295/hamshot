package hamshot

import circt.stage.ChiselStage
import java.io.File
import scala.io.Source
import toml.derivation.auto._

object Cli {
  def main(args: Array[String]): Unit = {
    var targetDir = "."
    var configPath: Option[String] = None

    val iterator = args.iterator
    while (iterator.hasNext) {
      iterator.next() match {
        case "--target-dir" if iterator.hasNext =>
          targetDir = iterator.next()
        case "--config" if iterator.hasNext =>
          configPath = Some(iterator.next())
        case other =>
          sys.error(s"Unknown argument: $other")
      }
    }

    implicit val p: HamshotParameter = configPath match {
      case Some(path) =>
        val file = new File(path)
        if (!file.isFile)
          sys.error(s"Config '$path' not found")
        val source = Source.fromFile(file)
        val text   =
          try source.mkString
          finally source.close()
        toml.Toml.parseAs[HamshotParameter](text) match {
          case Right(param) => param
          case Left(error)  => sys.error(s"Error when parsing config: $error")
        }
      case None =>
        HamshotParameter()
    }

    println(p)

    ChiselStage.emitSystemVerilogFile(
      new Hamshot(),
      Array("--target-dir", targetDir),
      firtoolOpts = Array("--lowering-options=disallowLocalVariables"),
    )
  }
}
