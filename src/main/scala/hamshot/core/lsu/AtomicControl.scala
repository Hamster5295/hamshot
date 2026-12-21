package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.core.rob.Completion
import hamshot.core.rob.RetireEntry
import hamshot.core.rob.RobConfig
import hamshot.isa.OpClass

class AtomicControlIO(implicit p: HamshotParameters[_]) extends Bundle {
  val headEntry    = Input(new RetireEntry)
  val serialAtHead = Input(Bool())
  val head         = Input(UInt(RobConfig.IdxWidth.W))
  val headPd       = Input(UInt(p.PhysWidth.W))
  val csrSource    = Input(UInt(32.W))
  val lsuIdle      = Input(Bool())
  val trapValid    = Input(Bool())
  val branchFlush  = Input(Bool())
  val storeRetire  = Input(Bool())
  val storeAddr    = Input(UInt(32.W))

  val dmem      = new DataPort
  val comp      = Output(new Completion)
  val readSel2  = Output(Bool())
  val busActive = Output(Bool())
}

/** Serializes ROB-head atomic instructions and wraps the AtomicUnit engine. */
class AtomicControl(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new AtomicControlIO)

  private val sIdle = 0.U(2.W)
  private val sRead = 1.U(2.W)
  private val sWait = 2.U(2.W)

  private val state      = RegInit(sIdle)
  private val atomicAddr = RegInit(0.U(32.W))

  private val atomicHead =
    io.serialAtHead && io.headEntry.info.opClass === OpClass.atomic

  private val atomicReq = WireDefault(0.U.asTypeOf(new AtomicReq))
  atomicReq.op   := io.headEntry.info.atomicOp
  atomicReq.addr := atomicAddr
  atomicReq.src2 := io.csrSource

  private val atomic = Module(new AtomicUnit)

  atomic.io.req.valid   := state === sRead && atomicHead && !io.trapValid
  atomic.io.req.bits    := atomicReq
  atomic.io.trapValid   := io.trapValid
  atomic.io.branchFlush := io.branchFlush
  atomic.io.storeRetire := io.storeRetire
  atomic.io.storeAddr   := io.storeAddr

  when(io.trapValid) {
    state := sIdle
  }.otherwise {
    switch(state) {
      is(sIdle) {
        when(atomicHead && io.lsuIdle && !atomic.io.busy) {
          atomicAddr := io.csrSource + io.headEntry.info.imm
          state      := sRead
        }
      }
      is(sRead) {
        when(atomic.io.req.ready) {
          state := sWait
        }
      }
      is(sWait) {
        when(atomic.io.resp.valid) {
          state := sIdle
        }
      }
    }
  }

  private val comp = WireDefault(0.U.asTypeOf(new Completion))
  comp.valid  := state === sWait && atomic.io.resp.valid && !io.trapValid
  comp.idx    := io.head
  comp.pd     := io.headPd
  comp.result := atomic.io.resp.bits.result
  when(atomic.io.resp.bits.exc) {
    comp.exc   := true.B
    comp.cause := atomic.io.resp.bits.cause
    comp.tval  := atomic.io.resp.bits.tval
  }

  io.comp      := comp
  io.readSel2  := state === sRead
  io.busActive := atomic.io.busActive

  io.dmem.req.valid         := atomic.io.dmem.req.valid
  io.dmem.req.bits          := atomic.io.dmem.req.bits
  atomic.io.dmem.req.ready  := io.dmem.req.ready
  io.dmem.resp.ready        := atomic.io.dmem.resp.ready
  atomic.io.dmem.resp.valid := io.dmem.resp.valid
  atomic.io.dmem.resp.bits  := io.dmem.resp.bits
}
