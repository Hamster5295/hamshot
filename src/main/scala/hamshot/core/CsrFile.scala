package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

object CsrAddr {
  val Fflags        = "h001".U(12.W)
  val Frm           = "h002".U(12.W)
  val Fcsr          = "h003".U(12.W)
  val Mstatus       = "h300".U(12.W)
  val Misa          = "h301".U(12.W)
  val Medeleg       = "h302".U(12.W)
  val Mideleg       = "h303".U(12.W)
  val Mie           = "h304".U(12.W)
  val Mtvec         = "h305".U(12.W)
  val Mcounteren    = "h306".U(12.W)
  val Mstatush      = "h310".U(12.W)
  val Mcountinhibit = "h320".U(12.W)
  val Mscratch      = "h340".U(12.W)
  val Mepc          = "h341".U(12.W)
  val Mcause        = "h342".U(12.W)
  val Mtval         = "h343".U(12.W)
  val Mip           = "h344".U(12.W)
  val Mcycle        = "hb00".U(12.W)
  val Mcycleh       = "hb80".U(12.W)
  val Minstret      = "hb02".U(12.W)
  val Minstreth     = "hb82".U(12.W)
  val Cycle         = "hc00".U(12.W)
  val Cycleh        = "hc80".U(12.W)
  val Time          = "hc01".U(12.W)
  val Timeh         = "hc81".U(12.W)
  val Instret       = "hc02".U(12.W)
  val Instreth      = "hc82".U(12.W)
  val Mvendorid     = "hf11".U(12.W)
  val Marchid       = "hf12".U(12.W)
  val Mimpid        = "hf13".U(12.W)
  val Mhartid       = "hf14".U(12.W)
}

class CsrWrite extends Bundle {
  val addr = UInt(12.W)
  val data = UInt(32.W)
}

class TrapReq extends Bundle {
  val interrupt = Bool()
  val cause     = UInt(6.W)
  val tval      = UInt(32.W)
  val pc        = UInt(32.W)
}

class InterruptInputs extends Bundle {
  val software = Bool()
  val timer    = Bool()
  val external = Bool()
}

class CsrState extends Bundle {
  val mstatus  = UInt(32.W)
  val misa     = UInt(32.W)
  val mie      = UInt(32.W)
  val mtvec    = UInt(32.W)
  val mscratch = UInt(32.W)
  val mepc     = UInt(32.W)
  val mcause   = UInt(32.W)
  val mtval    = UInt(32.W)
  val mip      = UInt(32.W)
  val mcycle   = UInt(64.W)
  val minstret = UInt(64.W)
  val fflags   = UInt(5.W)
  val frm      = UInt(3.W)
  val fcsr     = UInt(32.W)
}

class CsrFileIO extends Bundle {
  val readAddr  = Input(UInt(12.W))
  val readData  = Output(UInt(32.W))
  val readValid = Output(Bool())
  val readWrite = Output(Bool())

  val write = Input(Valid(new CsrWrite))

  val trap   = Input(Valid(new TrapReq))
  val trapPc = Output(UInt(32.W))
  val mret   = Input(Bool())
  val mretPc = Output(UInt(32.W))

  val interrupts = Input(new InterruptInputs)
  val irq        = Output(Valid(UInt(6.W)))

  val frm     = Output(UInt(3.W))
  val fpFlags = Input(Valid(UInt(5.W)))
  val fpDirty = Input(Bool())

  val instRetire = Input(UInt(2.W))

  val state = Output(new CsrState)
}

/**
  * Machine-mode CSR file and interrupt controller.
  *
  * `readData`/`readValid`/`readWrite` are combinational from `readAddr`.
  * State updates happen on the rising edge with priority trap > mret > CSR write.
  * Store/load CSR writes from the CSR instruction are expected to be issued
  * after their read has been resolved. `trapPc` is combinational from the pending
  * trap request and `mtvec`; `irq` is a combinational Valid bundle derived from
  * the level-sensitive interrupt inputs, `mie`, `mip`, and `mstatus.MIE`.
  * Counter CSRs increment every cycle/retirement and are not timing-comparable
  * with an external reference model.
  */
class CsrFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new CsrFileIO)

  val misaValue =
    if (p.ExtF) "h40001124".U(32.W) else "h40001104".U(32.W)

  val mstatusReg = RegInit("h00001800".U(32.W))
  val mtvecReg   = RegInit(0.U(32.W))
  val mscratch   = RegInit(0.U(32.W))
  val mepcReg    = RegInit(0.U(32.W))
  val mcauseReg  = RegInit(0.U(32.W))
  val mtvalReg   = RegInit(0.U(32.W))
  val mieReg     = RegInit(0.U(32.W))
  val mcycle     = RegInit(0.U(64.W))
  val minstret   = RegInit(0.U(64.W))
  val fflagsReg  = RegInit(0.U(5.W))
  val frmReg     = RegInit(0.U(3.W))

  io.frm := frmReg

  val mstatusBase = (mstatusReg & "h00006088".U) | "h00001800".U
  val mstatusFS   = mstatusBase(14, 13)
  val mstatus     = mstatusBase |
    Mux(mstatusFS === 3.U, "h80000000".U, 0.U)

  val mip = Cat(
    0.U(20.W),
    io.interrupts.external,
    0.U(3.W),
    io.interrupts.timer,
    0.U(3.W),
    io.interrupts.software,
    0.U(3.W),
  )

  val pending = mip & mieReg
  io.irq.valid := mstatus(3) && pending(11, 3).orR
  io.irq.bits  := Mux(
    pending(11),
    11.U,
    Mux(pending(3), 3.U, Mux(pending(7), 7.U, 0.U)),
  )

  val mtvecBase  = Cat(mtvecReg(31, 2), "b00".U(2.W))
  val trapVector = Mux(
    io.trap.bits.interrupt && mtvecReg(1, 0) === 1.U,
    mtvecBase + Cat(io.trap.bits.cause, "b00".U(2.W)),
    mtvecBase,
  )
  io.trapPc := trapVector
  io.mretPc := mepcReg

  val readData  = WireDefault(0.U(32.W))
  val readValid = WireDefault(false.B)
  val readWrite = WireDefault(false.B)

  val isHpmEvent   = (io.readAddr >= "h323".U) && (io.readAddr <= "h33f".U)
  val isHpmCounter = ((io.readAddr >= "hb03".U) && (io.readAddr <= "hb1f".U)) ||
    ((io.readAddr >= "hb83".U) && (io.readAddr <= "hb9f".U))

  when(isHpmEvent || isHpmCounter) {
    readData  := 0.U
    readValid := true.B
    readWrite := true.B
  }.otherwise {
    switch(io.readAddr) {
      is(CsrAddr.Fflags) {
        when(p.ExtF.B && mstatusFS =/= 0.U) {
          readData  := Cat(0.U(27.W), fflagsReg)
          readValid := true.B
          readWrite := true.B
        }
      }
      is(CsrAddr.Frm) {
        when(p.ExtF.B && mstatusFS =/= 0.U) {
          readData  := Cat(0.U(29.W), frmReg)
          readValid := true.B
          readWrite := true.B
        }
      }
      is(CsrAddr.Fcsr) {
        when(p.ExtF.B && mstatusFS =/= 0.U) {
          readData  := Cat(0.U(24.W), frmReg, fflagsReg)
          readValid := true.B
          readWrite := true.B
        }
      }
      is(CsrAddr.Mstatus) {
        readData  := mstatus
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Misa) {
        readData  := misaValue
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Medeleg) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mideleg) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mie) {
        readData  := mieReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mtvec) {
        readData  := mtvecReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mcounteren) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mstatush) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mcountinhibit) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mscratch) {
        readData  := mscratch
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mepc) {
        readData  := mepcReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mcause) {
        readData  := mcauseReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mtval) {
        readData  := mtvalReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mip) {
        readData  := mip
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mcycle) {
        readData  := mcycle(31, 0)
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mcycleh) {
        readData  := mcycle(63, 32)
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Minstret) {
        readData  := minstret(31, 0)
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Minstreth) {
        readData  := minstret(63, 32)
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Cycle) {
        readData  := mcycle(31, 0)
        readValid := true.B
      }
      is(CsrAddr.Cycleh) {
        readData  := mcycle(63, 32)
        readValid := true.B
      }
      is(CsrAddr.Time) {
        readData  := 0.U
        readValid := true.B
      }
      is(CsrAddr.Timeh) {
        readData  := 0.U
        readValid := true.B
      }
      is(CsrAddr.Instret) {
        readData  := minstret(31, 0)
        readValid := true.B
      }
      is(CsrAddr.Instreth) {
        readData  := minstret(63, 32)
        readValid := true.B
      }
      is(CsrAddr.Mvendorid) {
        readData  := 0.U
        readValid := true.B
      }
      is(CsrAddr.Marchid) {
        readData  := 0.U
        readValid := true.B
      }
      is(CsrAddr.Mimpid) {
        readData  := 0.U
        readValid := true.B
      }
      is(CsrAddr.Mhartid) {
        readData  := 0.U
        readValid := true.B
      }
    }
  }

  io.readData  := readData
  io.readValid := readValid
  io.readWrite := readWrite

  val nextMcycle = WireDefault(mcycle + 1.U)
  // Register retire counts before the 64-bit counter mux; CSR reads are
  // serialized so the one-cycle counter lag is not observable.
  val instRetire     = RegNext(io.instRetire, 0.U(2.W))
  val minstretPlus1  = minstret + 1.U
  val minstretPlus2  = minstret + 2.U
  val minstretRetire = Mux(
    instRetire(1),
    minstretPlus2,
    Mux(instRetire(0), minstretPlus1, minstret),
  )
  val nextMinstret = WireDefault(minstretRetire)

  when(io.trap.valid) {
    val old = mstatus
    mstatusReg :=
      ((old & "hffffff77".U) |
        Mux(old(3), "h00000080".U, 0.U) | "h00001800".U)
    mepcReg   := io.trap.bits.pc
    mcauseReg := Cat(io.trap.bits.interrupt, 0.U(25.W), io.trap.bits.cause)
    mtvalReg  := Mux(io.trap.bits.interrupt, 0.U, io.trap.bits.tval)
  }.elsewhen(io.mret) {
    val old = mstatus
    mstatusReg :=
      ((old & "hffffff77".U) |
        Mux(old(7), "h00000008".U, 0.U) | "h00000080".U | "h00001800".U)
  }.elsewhen(io.write.valid) {
    switch(io.write.bits.addr) {
      is(CsrAddr.Fflags) {
        fflagsReg := io.write.bits.data(4, 0)
      }
      is(CsrAddr.Frm) {
        frmReg := io.write.bits.data(2, 0)
      }
      is(CsrAddr.Fcsr) {
        frmReg    := io.write.bits.data(7, 5)
        fflagsReg := io.write.bits.data(4, 0)
      }
      is(CsrAddr.Mstatus) {
        mstatusReg :=
          (io.write.bits.data & "h00006088".U) | "h00001800".U
      }
      is(CsrAddr.Misa) {}
      is(CsrAddr.Medeleg) {}
      is(CsrAddr.Mideleg) {}
      is(CsrAddr.Mie) {
        mieReg := io.write.bits.data & "h00000888".U
      }
      is(CsrAddr.Mtvec) {
        val mode = Mux(io.write.bits.data(1, 0) === 1.U, 1.U(2.W), 0.U(2.W))
        mtvecReg := Cat(io.write.bits.data(31, 2), mode)
      }
      is(CsrAddr.Mcounteren) {}
      is(CsrAddr.Mstatush) {}
      is(CsrAddr.Mcountinhibit) {}
      is(CsrAddr.Mscratch)(mscratch := io.write.bits.data)
      is(CsrAddr.Mepc)(mepcReg      := io.write.bits.data & "hfffffffe".U)
      is(CsrAddr.Mcause)(mcauseReg  := io.write.bits.data)
      is(CsrAddr.Mtval)(mtvalReg    := io.write.bits.data)
      is(CsrAddr.Mip) {}
      is(CsrAddr.Mcycle) {
        nextMcycle := Cat(mcycle(63, 32), io.write.bits.data)
      }
      is(CsrAddr.Mcycleh) {
        nextMcycle := Cat(io.write.bits.data, mcycle(31, 0))
      }
      is(CsrAddr.Minstret) {
        nextMinstret := Cat(minstret(63, 32), io.write.bits.data)
      }
      is(CsrAddr.Minstreth) {
        nextMinstret := Cat(io.write.bits.data, minstret(31, 0))
      }
    }
  }

  when(!io.trap.valid && !io.mret && !io.write.valid && io.fpDirty &&
    mstatusFS =/= 0.U) {
    mstatusReg := (mstatusReg & "hffff9fff".U) | "h00006000".U
  }

  when(io.fpFlags.valid) {
    fflagsReg := fflagsReg | io.fpFlags.bits
  }

  mcycle   := nextMcycle
  minstret := nextMinstret

  io.state.mstatus  := mstatus
  io.state.misa     := misaValue
  io.state.mie      := mieReg
  io.state.mtvec    := mtvecReg
  io.state.mscratch := mscratch
  io.state.mepc     := mepcReg
  io.state.mcause   := mcauseReg
  io.state.mtval    := mtvalReg
  io.state.mip      := mip
  io.state.mcycle   := mcycle
  io.state.minstret := minstret
  io.state.fflags   := fflagsReg
  io.state.frm      := frmReg
  io.state.fcsr     := Cat(0.U(24.W), frmReg, fflagsReg)
}
