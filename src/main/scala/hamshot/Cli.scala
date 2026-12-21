package hamshot

import com.gu.spy._
import hammer._
import hamshot.soc.HamshotDual
import org.rogach.scallop._
import os.Path
import toml.derivation.auto._

class CliConf(args: Seq[String]) extends ScallopConf(args) {
  val config =
    opt[String](descr = "Provides a toml config for Hamshot to generate from")
  val output =
    opt[String](
      "target-dir",
      short = 'o',
      descr = "The output dir of Hamshot.sv",
    )
  val core =
    opt[String](
      "core",
      default = Some("single"),
      descr = "Core system to elaborate: single or dual",
    )
  verify()
  require(
    Seq("single", "dual").contains(core()),
    s"--core must be single or dual, got '${core()}'",
  )
}

object Cli extends App {
  println(
    """    __  __                     __          __ 
   / / / /___ _____ ___  _____/ /_  ____  / /_
  / /_/ / __ `/ __ `__ \/ ___/ __ \/ __ \/ __/
 / __  / /_/ / / / / / (__  ) / / / /_/ / /_  
/_/ /_/\__,_/_/ /_/ /_/____/_/ /_/\____/\__/  
                                              
""",
  )
  println("Hamster's 2-Issue RISC-V CPU")
  val cli = new CliConf(args.toSeq)

  val conf = if (cli.config.isDefined) {
    val path = Path(cli.config.getOrElse(""), os.pwd)
    if (!os.exists(path)) {
      println(s"> Config '${path}' not found, using default Parameters")
      HamshotParameters()
    } else {
      val result = toml.Toml.parseAs[HamshotParameters](os.read(path))
      result match {
        case Right(param) => param
        case Left(e)      => {
          println(s"> Error when parsing config: $e")
          sys.exit(1)
        }
      }
    }
  } else {
    println("> Config not provided, using default Parameters")
    HamshotParameters()
  }

  println()
  println(conf.spy)

  // Generate in the current directory when not specified
  val out         = cli.output.getOrElse(".")
  val wrappedArgs = Array("--target-dir", out)
  val firOpts     = conf.FirOpts.toArray

  println()

  println(s"> Generating SystemVerilog (${cli.core()})...")
  cli.core() match {
    case "dual" => Export(new HamshotDual()(conf), wrappedArgs, firOpts)
    case _      => Export(new Hamshot()(conf), wrappedArgs, firOpts)
  }
  println(s"> Generated SystemVerilog in ${Path(out, os.pwd).toString()}")
}
