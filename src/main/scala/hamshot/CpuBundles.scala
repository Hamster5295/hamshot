package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.CsrState
import hamshot.core.InterruptInputs

class FetchReq extends Bundle {
  val addr = UInt(32.W)
}

class FetchResp extends Bundle {
  val inst  = UInt(64.W)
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
  val valid     = Bool()
  val pc        = UInt(32.W)
  val inst      = UInt(32.W)
  val regWrite  = Bool()
  val rd        = UInt(5.W)
  val wdata     = UInt(32.W)
  val trap      = Bool()
  val interrupt = Bool()
  val store     = Bool()
  val storeAddr = UInt(32.W)
  val storeData = UInt(32.W)
  val storeStrb = UInt(4.W)

  val valid1     = Bool()
  val pc1        = UInt(32.W)
  val inst1      = UInt(32.W)
  val regWrite1  = Bool()
  val rd1        = UInt(5.W)
  val wdata1     = UInt(32.W)
  val store1     = Bool()
  val storeAddr1 = UInt(32.W)
  val storeData1 = UInt(32.W)
  val storeStrb1 = UInt(4.W)
}

class SimState extends Bundle {
  val pc   = UInt(32.W)
  val regs = Vec(32, UInt(32.W))
  val csrs = new CsrState
}

class SimStats extends Bundle {
  val branch     = Bool()
  val branchMiss = Bool()
}

class CoreIO extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = Output(new CommitTrace)
  val state      = Output(new SimState)
  val stats      = Output(new SimStats)
}

class HamshotIO extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = Output(new CommitTrace)
  val state      = Output(new SimState)
  val stats      = Output(new SimStats)
}
