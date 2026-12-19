package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.DataPort
import hamshot.HamshotParameter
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

class AtomicUnitIO(implicit p: HamshotParameter) extends Bundle {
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
class AtomicUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new AtomicUnitIO)

  private val sIdle   = 0.U(3.W)
  private val sRdReq  = 1.U(3.W)
  private val sRdResp = 2.U(3.W)
  private val sWrReq  = 3.U(3.W)
  private val sWrResp = 4.U(3.W)
  private val sResp   = 5.U(3.W)

  private val state     = RegInit(sIdle)
  private val opReg     = RegInit(AtomicOp.lr)
  private val addrReg   = RegInit(0.U(32.W))
  private val src2Reg   = RegInit(0.U(32.W))
  private val wrDataReg = RegInit(0.U(32.W))
  private val resReg    = RegInit(0.U(32.W))
  private val excReg    = RegInit(false.B)
  private val causeReg  = RegInit(0.U(6.W))
  private val tvalReg   = RegInit(0.U(32.W))

  private val resvValid = RegInit(false.B)
  private val resvAddr  = RegInit(0.U(30.W))

  private def amoResult(op: AtomicOp.Type, old: UInt, src: UInt): UInt = {
    val result = WireDefault(0.U(32.W))
    switch(op) {
      is(AtomicOp.add)(result    := old + src)
      is(AtomicOp.swap)(result   := src)
      is(AtomicOp.xor)(result    := old ^ src)
      is(AtomicOp.bitAnd)(result := old & src)
      is(AtomicOp.bitOr)(result  := old | src)
      is(AtomicOp.min)(result    := Mux(old.asSInt < src.asSInt, old, src))
      is(AtomicOp.max)(result    := Mux(old.asSInt > src.asSInt, old, src))
      is(AtomicOp.minu)(result   := Mux(old < src, old, src))
      is(AtomicOp.maxu)(result   := Mux(old > src, old, src))
    }
    result
  }

  private val wordAddr  = Cat(addrReg(31, 2), 0.U(2.W))
  private val isAligned = io.req.bits.addr(1, 0) === 0.U

  io.req.ready := state === sIdle && !io.trapValid
  io.busy      := state =/= sIdle
  io.busActive :=
    state === sRdReq || state === sRdResp ||
      state === sWrReq || state === sWrResp

  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := false.B
  io.dmem.req.bits.addr  := wordAddr
  io.dmem.req.bits.wdata := wrDataReg
  io.dmem.req.bits.wstrb := 0.U
  io.dmem.resp.ready     := false.B

  io.resp.valid       := state === sResp
  io.resp.bits.result := resReg
  io.resp.bits.exc    := excReg
  io.resp.bits.cause  := causeReg
  io.resp.bits.tval   := tvalReg

  switch(state) {
    is(sIdle) {
      when(io.req.valid && io.req.ready) {
        opReg   := io.req.bits.op
        addrReg := io.req.bits.addr
        src2Reg := io.req.bits.src2
        excReg  := false.B
        resReg  := 0.U
        when(!isAligned) {
          excReg   := true.B
          causeReg := Mux(
            io.req.bits.op === AtomicOp.lr,
            TrapCause.LoadAddressMisaligned.U,
            TrapCause.StoreAddressMisaligned.U,
          )
          tvalReg := io.req.bits.addr
          state   := sResp
        }.elsewhen(io.req.bits.op === AtomicOp.lr) {
          state := sRdReq
        }.elsewhen(io.req.bits.op === AtomicOp.sc) {
          val resvHit =
            resvValid && resvAddr === io.req.bits.addr(31, 2)
          resvValid := false.B
          when(resvHit) {
            wrDataReg := io.req.bits.src2
            state     := sWrReq
          }.otherwise {
            resReg := 1.U
            state  := sResp
          }
        }.otherwise {
          resvValid := false.B
          state     := sRdReq
        }
      }
    }
    is(sRdReq) {
      io.dmem.req.valid      := true.B
      io.dmem.req.bits.write := false.B
      io.dmem.req.bits.addr  := wordAddr
      io.dmem.req.bits.wdata := 0.U
      io.dmem.req.bits.wstrb := 0.U
      when(io.dmem.req.fire) {
        state := sRdResp
      }
    }
    is(sRdResp) {
      io.dmem.resp.ready := true.B
      when(io.dmem.resp.valid) {
        when(opReg === AtomicOp.lr) {
          when(io.dmem.resp.bits.fault) {
            excReg   := true.B
            causeReg := Mux(
              io.dmem.resp.bits.pageFault,
              TrapCause.LoadPageFault.U,
              TrapCause.LoadAccessFault.U,
            )
            tvalReg := addrReg
            resReg  := 0.U
          }.otherwise {
            resReg    := io.dmem.resp.bits.rdata
            resvValid := true.B
            resvAddr  := addrReg(31, 2)
          }
          state := sResp
        }.otherwise {
          when(io.dmem.resp.bits.fault) {
            excReg   := true.B
            causeReg := Mux(
              io.dmem.resp.bits.pageFault,
              TrapCause.StorePageFault.U,
              TrapCause.StoreAccessFault.U,
            )
            tvalReg := addrReg
            resReg  := 0.U
            state   := sResp
          }.otherwise {
            resReg    := io.dmem.resp.bits.rdata
            wrDataReg := amoResult(
              opReg,
              io.dmem.resp.bits.rdata,
              src2Reg,
            )
            state := sWrReq
          }
        }
      }
    }
    is(sWrReq) {
      io.dmem.req.valid      := true.B
      io.dmem.req.bits.write := true.B
      io.dmem.req.bits.addr  := wordAddr
      io.dmem.req.bits.wdata := wrDataReg
      io.dmem.req.bits.wstrb := "b1111".U(4.W)
      when(io.dmem.req.fire) {
        state := sWrResp
      }
    }
    is(sWrResp) {
      io.dmem.resp.ready := true.B
      when(io.dmem.resp.valid) {
        when(io.dmem.resp.bits.fault) {
          excReg   := true.B
          causeReg := Mux(
            io.dmem.resp.bits.pageFault,
            TrapCause.StorePageFault.U,
            TrapCause.StoreAccessFault.U,
          )
          tvalReg := addrReg
          resReg  := 0.U
        }
        state := sResp
      }
    }
    is(sResp) {
      state := sIdle
    }
  }

  // Same-word stores that retire in program order invalidate the reservation.
  when(io.storeRetire && resvValid &&
    io.storeAddr(31, 2) === resvAddr) {
    resvValid := false.B
  }
  when(io.branchFlush || io.trapValid) {
    resvValid := false.B
    state     := sIdle
  }
}
