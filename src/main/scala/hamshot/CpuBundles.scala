package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.CsrState
import hamshot.core.InterruptInputs

/** Instruction fetch request. The address must be 8-byte aligned for 64-bit fetch. */
class FetchReq extends Bundle {
  val addr = UInt(32.W)
}

/** Aligned 64-bit fetch response for the accepted request. */
class FetchResp extends Bundle {
  val inst  = UInt(64.W)
  val fault = Bool()
}

/**
  * Instruction fetch port.
  *
  * Requests and responses are decoupled and may have multiple requests in flight.
  * Responses must return in request order. Request acceptance is independent of
  * response acceptance. The fetch unit may assert `resp.ready` independently and
  * expects response payload to remain stable while `resp.valid && !resp.ready`.
  */
class FetchPort extends Bundle {
  val req  = Decoupled(new FetchReq)
  val resp = Flipped(Decoupled(new FetchResp))
}

/** Word-aligned 32-bit data request with byte write strobes. */
class DataReq extends Bundle {
  val write = Bool()
  val addr  = UInt(32.W)
  val wdata = UInt(32.W)
  val wstrb = UInt(4.W)
}

/** 32-bit data response returning the aligned word containing `addr`. */
class DataResp extends Bundle {
  val rdata = UInt(32.W)
  val fault = Bool()
}

/**
  * Data memory port. Requests and responses are decoupled and ordered. The
  * response payload must remain stable while `resp.valid && !resp.ready`.
  */
class DataPort extends Bundle {
  val req  = Decoupled(new DataReq)
  val resp = Flipped(Decoupled(new DataResp))
}

/**
  * Per-cycle retirement trace. `valid` and `valid1` are single-cycle pulses;
  * both may be asserted in the same cycle for a dual retire. `trap` and
  * `interrupt` are only reported on slot 0. `storeAddr` is word aligned and
  * `storeStrb` selects the active byte lanes of `storeData`.
  */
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

/** Architectural state after the most recent clock edge. */
class SimState extends Bundle {
  val pc   = UInt(32.W)
  val regs = Vec(32, UInt(32.W))
  val csrs = new CsrState
}

/** Single-cycle branches and branch-miss pulses for performance accounting. */
class SimStats extends Bundle {
  val branch     = Bool()
  val branchMiss = Bool()
}

/**
  * Simulation-only observation port. Present only when `HamshotParameter.Sim`
  * is enabled. `trace` is combinational from the current-cycle commit decision,
  * `state` is registered architectural state, and `stats` are single-cycle
  * event pulses for the current cycle.
  */
class SimPort extends Bundle {
  val trace = new CommitTrace
  val state = new SimState
  val stats = new SimStats
}

/** Core top-level interface. All memory and interrupt inputs are sampled in the cycle they are high. */
class HamshotCoreIO(implicit p: HamshotParameter) extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
}

/** Chip-level core interface with the same port contracts as [[HamshotCoreIO]]. */
class HamshotIO(implicit p: HamshotParameter) extends Bundle {
  val imem       = new FetchPort
  val dmem       = new DataPort
  val interrupts = Input(new InterruptInputs)
  val sim        = if (p.Sim) Some(Output(new SimPort)) else None
}
