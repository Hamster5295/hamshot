package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.FetchPort
import hamshot.HamshotParameter
import hamshot.isa.RvcExpander

class FetchInst extends Bundle {
  val pc         = UInt(32.W)
  val inst       = UInt(32.W)
  val raw        = UInt(32.W)
  val len        = UInt(3.W)
  val legal      = Bool()
  val fault      = Bool()
  val faultCause = UInt(6.W)
  val faultTval  = UInt(32.W)
}

class FetchRedirect extends Bundle {
  val pc = UInt(32.W)
}

class FetchUnitIO extends Bundle {
  val imem     = new FetchPort
  val redirect = Flipped(Valid(new FetchRedirect))
  val out      = Output(Vec(2, new FetchInst))
  val outValid = Output(Vec(2, Bool()))
  val pop      = Input(UInt(2.W))
}

class FetchUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new FetchUnitIO)

  object FState extends ChiselEnum {
    val idle, waitReq0, waitResp0, align, waitReq1, waitResp1, halted = Value
  }

  import FState._

  val state = RegInit(idle)

  val fetchPc         = RegInit(p.resetVector.U(32.W))
  val wordReg         = RegInit(0.U(32.W))
  val redirectPending = RegInit(false.B)
  val redirectTarget  = RegInit(0.U(32.W))

  val entries = RegInit(VecInit(Seq.fill(4)(0.U.asTypeOf(new FetchInst))))
  val qHead   = RegInit(0.U(2.W))
  val qTail   = RegInit(0.U(2.W))
  val qCount  = RegInit(0.U(3.W))

  val rvc0 = Module(new RvcExpander)
  val rvc1 = Module(new RvcExpander)
  rvc0.io.inst := wordReg(15, 0)
  rvc1.io.inst := wordReg(31, 16)

  val popCount = io.pop
  val postPop  = qCount - popCount
  val freeOne  = postPop <= 3.U
  val freeTwo  = postPop <= 2.U

  val head1Idx = Mux(qHead === "b11".U(2.W), 0.U(2.W), qHead + 1.U)

  io.out(0)      := entries(qHead)
  io.out(1)      := entries(head1Idx)
  io.outValid(0) := qCount =/= 0.U && !io.redirect.valid
  io.outValid(1) := qCount > 1.U && !io.redirect.valid

  io.imem.req.valid     := false.B
  io.imem.req.bits.addr := Cat(fetchPc(31, 2), 0.U(2.W))
  io.imem.resp.ready    := false.B

  val enqValid0 = WireDefault(false.B)
  val enqValid1 = WireDefault(false.B)
  val enq0      = WireDefault(0.U.asTypeOf(new FetchInst))
  val enq1      = WireDefault(0.U.asTypeOf(new FetchInst))

  def makeInst(
      pcV:    UInt,
      instV:  UInt,
      rawV:   UInt,
      lenV:   UInt,
      legalV: Bool,
      faultV: Bool,
      causeV: UInt,
      tvalV:  UInt,
  ): FetchInst = {
    val result = Wire(new FetchInst)
    result.pc         := pcV
    result.inst       := instV
    result.raw        := rawV
    result.len        := lenV
    result.legal      := legalV
    result.fault      := faultV
    result.faultCause := causeV
    result.faultTval  := tvalV
    result
  }

  switch(state) {
    is(idle) {
      when(redirectPending) {
        fetchPc         := redirectTarget
        redirectPending := false.B
      }.elsewhen(!io.redirect.valid && freeOne) {
        when(fetchPc(0)) {
          enqValid0 := true.B
          enq0      := makeInst(
            fetchPc,
            0.U,
            0.U,
            2.U,
            false.B,
            true.B,
            0.U,
            fetchPc,
          )
          state := halted
        }.otherwise {
          state := waitReq0
        }
      }
    }

    is(waitReq0) {
      io.imem.req.valid     := true.B
      io.imem.req.bits.addr := Cat(fetchPc(31, 2), 0.U(2.W))
      when(io.imem.req.ready) {
        state := waitResp0
      }
    }

    is(waitResp0) {
      io.imem.resp.ready := true.B
      when(io.imem.resp.valid) {
        when(redirectPending) {
          fetchPc         := redirectTarget
          redirectPending := false.B
          state           := idle
        }.otherwise {
          wordReg := io.imem.resp.bits.inst
          when(io.imem.resp.bits.fault) {
            enqValid0 := true.B
            enq0      := makeInst(
              fetchPc,
              0.U,
              0.U,
              2.U,
              false.B,
              true.B,
              1.U,
              fetchPc,
            )
            state := halted
          }.otherwise {
            state := align
          }
        }
      }
    }

    is(align) {
      when(redirectPending) {
        fetchPc         := redirectTarget
        redirectPending := false.B
        state           := idle
      }.elsewhen(!io.redirect.valid) {
        val lowCompressed  = wordReg(1, 0) =/= "b11".U
        val highCompressed = wordReg(17, 16) =/= "b11".U

        when(!fetchPc(1)) {
          when(lowCompressed) {
            when(highCompressed && freeTwo) {
              enqValid0 := true.B
              enqValid1 := true.B
              enq0      := makeInst(
                fetchPc,
                rvc0.io.expanded,
                wordReg(15, 0),
                2.U,
                rvc0.io.legal,
                false.B,
                0.U,
                0.U,
              )
              enq1 := makeInst(
                fetchPc + 2.U,
                rvc1.io.expanded,
                wordReg(31, 16),
                2.U,
                rvc1.io.legal,
                false.B,
                0.U,
                0.U,
              )
              fetchPc := fetchPc + 4.U
              state   := idle
            }.elsewhen(freeOne) {
              enqValid0 := true.B
              enq0      := makeInst(
                fetchPc,
                rvc0.io.expanded,
                wordReg(15, 0),
                2.U,
                rvc0.io.legal,
                false.B,
                0.U,
                0.U,
              )
              fetchPc := fetchPc + 2.U
              state   := idle
            }
          }.elsewhen(freeOne) {
            enqValid0 := true.B
            enq0      := makeInst(
              fetchPc,
              wordReg,
              wordReg,
              4.U,
              true.B,
              false.B,
              0.U,
              0.U,
            )
            fetchPc := fetchPc + 4.U
            state   := idle
          }
        }.otherwise {
          when(highCompressed) {
            when(freeOne) {
              enqValid0 := true.B
              enq0      := makeInst(
                fetchPc,
                rvc1.io.expanded,
                wordReg(31, 16),
                2.U,
                rvc1.io.legal,
                false.B,
                0.U,
                0.U,
              )
              fetchPc := fetchPc + 2.U
              state   := idle
            }
          }.otherwise {
            when(freeOne) {
              state := waitReq1
            }
          }
        }
      }
    }

    is(waitReq1) {
      io.imem.req.valid     := true.B
      io.imem.req.bits.addr := Cat(fetchPc(31, 2), 0.U(2.W)) + 4.U
      when(io.imem.req.ready) {
        state := waitResp1
      }
    }

    is(waitResp1) {
      io.imem.resp.ready := true.B
      when(io.imem.resp.valid) {
        when(redirectPending) {
          fetchPc         := redirectTarget
          redirectPending := false.B
          state           := idle
        }.elsewhen(io.imem.resp.bits.fault) {
          enqValid0 := true.B
          enq0      := makeInst(
            fetchPc,
            0.U,
            0.U,
            2.U,
            false.B,
            true.B,
            1.U,
            fetchPc + 2.U,
          )
          state := halted
        }.otherwise {
          val raw = Cat(io.imem.resp.bits.inst(15, 0), wordReg(31, 16))
          enqValid0 := true.B
          enq0      := makeInst(
            fetchPc,
            raw,
            raw,
            4.U,
            true.B,
            false.B,
            0.U,
            0.U,
          )
          fetchPc := fetchPc + 4.U
          state   := idle
        }
      }
    }

    is(halted) {
      when(redirectPending) {
        fetchPc         := redirectTarget
        redirectPending := false.B
        state           := idle
      }
    }
  }

  when(io.redirect.valid) {
    redirectPending := true.B
    redirectTarget  := io.redirect.bits.pc
    enqValid0       := false.B
    enqValid1       := false.B
  }

  val enqCount = Cat(0.U(1.W), enqValid0.asUInt) +
    Cat(0.U(1.W), enqValid1.asUInt)

  when(io.redirect.valid) {
    qHead  := 0.U
    qTail  := 0.U
    qCount := 0.U
  }.otherwise {
    when(enqValid0) {
      entries(qTail) := enq0
      when(enqValid1) {
        entries((qTail + 1.U)(1, 0)) := enq1
      }
    }
    qHead  := (qHead + popCount)(1, 0)
    qTail  := (qTail + enqCount)(1, 0)
    qCount := postPop + enqCount
  }
}
