package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.csr.CsrState
import hamshot.core.csr.InterruptInputs

/** Instruction fetch request. The address must be 8-byte aligned for 64-bit fetch. */
class FetchReq extends Bundle {
  val addr = UInt(32.W)
}

/** Aligned 64-bit fetch response for the accepted request. */
class FetchResp extends Bundle {
  val inst      = UInt(64.W)
  val fault     = Bool()
  val pageFault = Bool()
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
  val write     = Bool()
  val addr      = UInt(32.W)
  val wdata     = UInt(32.W)
  val wstrb     = UInt(4.W)
  val atomic    = Bool()
  val atomicOp  = UInt(4.W)
  val atomicSrc = UInt(32.W)
}

/** 32-bit data response returning the aligned word containing `addr`. */
class DataResp extends Bundle {
  val rdata     = UInt(32.W)
  val fault     = Bool()
  val pageFault = Bool()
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
  val pc    = UInt(32.W)
  val regs  = Vec(32, UInt(32.W))
  val fregs = Vec(32, UInt(32.W))
  val csrs  = new CsrState
}

/**
  * Single-cycle performance event pulses and counts.
  *
  * `branch` pulses when a control instruction resolves; `branchMiss` and
  * `redirect` pulse on a prediction mismatch that flushes the pipeline.
  * `issue` and `dispatch` are the numbers of instructions issued and allocated
  * in the cycle (0..2). Stall flags may overlap and count the cycles in which
  * the named condition is present.
  */
class SimStats extends Bundle {
  val branch     = Bool()
  val branchMiss = Bool()
  val redirect   = Bool()

  val issue    = UInt(2.W)
  val dispatch = UInt(2.W)

  val stallFetchEmpty  = Bool()
  val stallRobFull     = Bool()
  val stallDependency  = Bool()
  val stallSerial      = Bool()
  val stallMem         = Bool()
  val stallMdu         = Bool()
  val issue0           = Bool()
  val issue1           = Bool()
  val stallStageLoad   = Bool()
  val stallStageAsync  = Bool()
  val stallStageStore  = Bool()
  val branchMissBranch = Bool()
  val branchMissJal    = Bool()
  val branchMissJalr   = Bool()
  val stallStruct      = Bool()
  val stallSrcEmpty    = Bool()

  val icacheHit  = Bool()
  val icacheMiss = Bool()
  val dcacheHit  = Bool()
  val dcacheMiss = Bool()
}

/**
  * Simulation-only observation port. Present only when `HamshotParameters.Sim`
  * is enabled. `trace` is combinational from the current-cycle commit decision,
  * `state` is registered architectural state, and `stats` are single-cycle
  * event pulses for the current cycle.
  */
class SimPort extends Bundle {
  val trace = new CommitTrace
  val state = new SimState
  val stats = new SimStats
}
