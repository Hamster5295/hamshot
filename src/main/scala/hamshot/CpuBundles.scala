package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.InterruptInputs

class FetchReq extends Bundle {
  val addr = UInt(32.W)
}

class FetchResp extends Bundle {
  val inst  = UInt(32.W)
  val fault = Bool()
}

class FetchPort extends Bundle {
  val req  = Decoupled(new FetchReq)
  val resp = Flipped(Decoupled(new FetchResp))
}

class DataReq extends Bundle {
  val write = Bool()
  val addr  = UInt(32.W)
  val wdata = UInt(32.W)
  val wstrb = UInt(4.W)
}

class DataResp extends Bundle {
  val rdata = UInt(32.W)
  val fault = Bool()
}

class DataPort extends Bundle {
  val req  = Decoupled(new DataReq)
  val resp = Flipped(Decoupled(new DataResp))
}

class CommitTrace extends Bundle {
  val valid    = Bool()
  val pc       = UInt(32.W)
  val inst     = UInt(32.W)
  val regWrite = Bool()
  val rd       = UInt(5.W)
  val wdata    = UInt(32.W)
  val trap     = Bool()
}

class CoreIO extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = Output(new CommitTrace)
}

class HamshotIO extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = Output(new CommitTrace)
}
