package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameters
import hamshot.isa.AtomicOp
import hamshot.isa.TrapCause

class AtomicReq extends Bundle {
  val op   = AtomicOp()
  val addr = UInt(32.W)
  val src2 = UInt(32.W)
}

class AtomicResp extends Bundle {
  val result = UInt(32.W)
  val exc    = Bool()
  val cause  = UInt(6.W)
  val tval   = UInt(32.W)
}

class AtomicUnitIO(implicit p: HamshotParameters[_]) extends Bundle {
  val req  = Flipped(Decoupled(new AtomicReq))
  val resp = Valid(new AtomicResp)
  val dmem = new DataPort

  val busActive   = Output(Bool())
  val busy        = Output(Bool())
  val trapValid   = Input(Bool())
  val branchFlush = Input(Bool())
  val storeRetire = Input(Bool())
  val storeAddr   = Input(UInt(32.W))
}

/**
  * Serialized single-hart LR/SC/AMO engine.
  *
  * Executed only for the ROB-head serial atomic instruction, so all older
  * memory operations have already completed and no younger instruction has
  * been dispatched. Each memory operation consists of at most one read
  * request followed by at most one write request on the ordered data port.
  * The reservation is word-addressed and lives here; it is invalidated by
  * LR overwrite, SC, AMO, same-word retiring stores, mispredicts and traps.
  */
class AtomicUnit(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new AtomicUnitIO)

  // FSM & State

  private val sIdle = 0
  private val sReq  = 1
  private val sWait = 2
  private val sResp = 3
  private def stateBit(i: Int): UInt = 1.U(4.W) << i

  private val state        = RegInit(stateBit(sIdle))
  private val opReg        = RegInit(AtomicOp.lr)
  private val addrReg      = RegInit(0.U(32.W))
  private val src2Reg      = RegInit(0.U(32.W))
  private val resReg       = RegInit(0.U(32.W))
  private val excReg       = RegInit(false.B)
  private val causeReg     = RegInit(0.U(6.W))
  private val tvalReg      = RegInit(0.U(32.W))
  private val resvValid    = RegInit(false.B)
  private val resvAddr     = RegInit(0.U(30.W))
  private val storeRetireQ = RegNext(io.storeRetire, false.B)
  private val storeAddrQ   = RegNext(io.storeAddr(31, 2))

  // Request Decode & Interface

  private val wordAddr  = Cat(addrReg(31, 2), 0.U(2.W))
  private val isAligned = io.req.bits.addr(1, 0) === 0.U

  io.req.ready := state(sIdle) && !io.trapValid
  io.busy      := !state(sIdle)
  io.busActive := state(sReq) || state(sWait)

  io.dmem.req.valid          := false.B
  io.dmem.req.bits.write     := false.B
  io.dmem.req.bits.addr      := wordAddr
  io.dmem.req.bits.wdata     := 0.U
  io.dmem.req.bits.wstrb     := 0.U
  io.dmem.req.bits.atomic    := false.B
  io.dmem.req.bits.atomicOp  := 0.U
  io.dmem.req.bits.atomicSrc := src2Reg
  io.dmem.resp.ready         := false.B

  io.resp.valid       := state(sResp)
  io.resp.bits.result := resReg
  io.resp.bits.exc    := excReg
  io.resp.bits.cause  := causeReg
  io.resp.bits.tval   := tvalReg

  // FSM

  when(state(sIdle)) {
    when(io.req.valid && io.req.ready) {
      opReg   := io.req.bits.op
      addrReg := io.req.bits.addr
      src2Reg := io.req.bits.src2
      excReg  := false.B
      resReg  := 0.U
      val resvHit =
        resvValid && resvAddr === io.req.bits.addr(31, 2)
      when(!isAligned) {
        excReg   := true.B
        causeReg := Mux(
          io.req.bits.op === AtomicOp.lr,
          TrapCause.LoadAddressMisaligned.U,
          TrapCause.StoreAddressMisaligned.U,
        )
        tvalReg := io.req.bits.addr
        state   := stateBit(sResp)
      }.elsewhen(io.req.bits.op === AtomicOp.sc && !resvHit) {
        // A locally failed SC does not issue a bus transaction.
        resvValid := false.B
        resReg    := 1.U
        state     := stateBit(sResp)
      }.otherwise {
        when(io.req.bits.op =/= AtomicOp.lr) {
          resvValid := false.B
        }
        state := stateBit(sReq)
      }
    }
  }.elsewhen(state(sReq)) {
    io.dmem.req.valid          := true.B
    io.dmem.req.bits.write     := false.B
    io.dmem.req.bits.addr      := wordAddr
    io.dmem.req.bits.wdata     := 0.U
    io.dmem.req.bits.wstrb     := 0.U
    io.dmem.req.bits.atomic    := true.B
    io.dmem.req.bits.atomicOp  := opReg.asUInt
    io.dmem.req.bits.atomicSrc := src2Reg
    when(io.dmem.req.fire) {
      state := stateBit(sWait)
    }
  }.elsewhen(state(sWait)) {
    io.dmem.resp.ready := true.B
    when(io.dmem.resp.valid) {
      when(io.dmem.resp.bits.fault) {
        excReg   := true.B
        causeReg := Mux(
          opReg === AtomicOp.lr,
          Mux(
            io.dmem.resp.bits.pageFault,
            TrapCause.LoadPageFault.U,
            TrapCause.LoadAccessFault.U,
          ),
          Mux(
            io.dmem.resp.bits.pageFault,
            TrapCause.StorePageFault.U,
            TrapCause.StoreAccessFault.U,
          ),
        )
        tvalReg := addrReg
        resReg  := 0.U
      }.otherwise {
        resReg := io.dmem.resp.bits.rdata
        when(opReg === AtomicOp.lr) {
          resvValid := true.B
          resvAddr  := addrReg(31, 2)
        }
      }
      state := stateBit(sResp)
    }
  }.elsewhen(state(sResp)) {
    state := stateBit(sIdle)
  }

  // Reservation Invalidation

  // Same-word stores that retire in program order invalidate the reservation.
  // Register the retire event so the LSU store-address path stays off the
  // reservation comparator; atomics are serialized at ROB head, so the one
  // cycle delayed invalidation still precedes any younger SC evaluation.
  when(storeRetireQ && resvValid && storeAddrQ === resvAddr) {
    resvValid := false.B
  }
  when(io.branchFlush || io.trapValid) {
    resvValid := false.B
    state     := stateBit(sIdle)
  }
}
