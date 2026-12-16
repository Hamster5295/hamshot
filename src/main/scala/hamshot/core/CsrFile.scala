package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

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

  val misaValue = "h40001104".U(32.W)

  val mstatusReg = RegInit("h00001800".U(32.W))
  val mtvecReg   = RegInit(0.U(32.W))
  val mscratch   = RegInit(0.U(32.W))
  val mepcReg    = RegInit(0.U(32.W))
  val mcauseReg  = RegInit(0.U(32.W))
  val mtvalReg   = RegInit(0.U(32.W))
  val mieReg     = RegInit(0.U(32.W))
  val mcycle     = RegInit(0.U(64.W))
  val minstret   = RegInit(0.U(64.W))

  val mstatus = (mstatusReg & "h00000088".U) | "h00001800".U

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
      is("h300".U) {
        readData  := mstatus
        readValid := true.B
        readWrite := true.B
      }
      is("h301".U) {
        readData  := misaValue
        readValid := true.B
        readWrite := true.B
      }
      is("h302".U) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is("h303".U) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is("h304".U) {
        readData  := mieReg
        readValid := true.B
        readWrite := true.B
      }
      is("h305".U) {
        readData  := mtvecReg
        readValid := true.B
        readWrite := true.B
      }
      is("h306".U) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is("h310".U) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is("h320".U) {
        readData  := 0.U
        readValid := true.B
        readWrite := true.B
      }
      is("h340".U) {
        readData  := mscratch
        readValid := true.B
        readWrite := true.B
      }
      is("h341".U) {
        readData  := mepcReg
        readValid := true.B
        readWrite := true.B
      }
      is("h342".U) {
        readData  := mcauseReg
        readValid := true.B
        readWrite := true.B
      }
      is("h343".U) {
        readData  := mtvalReg
        readValid := true.B
        readWrite := true.B
      }
      is("h344".U) {
        readData  := mip
        readValid := true.B
        readWrite := true.B
      }
      is("hb00".U) {
        readData  := mcycle(31, 0)
        readValid := true.B
        readWrite := true.B
      }
      is("hb80".U) {
        readData  := mcycle(63, 32)
        readValid := true.B
        readWrite := true.B
      }
      is("hb02".U) {
        readData  := minstret(31, 0)
        readValid := true.B
        readWrite := true.B
      }
      is("hb82".U) {
        readData  := minstret(63, 32)
        readValid := true.B
        readWrite := true.B
      }
      is("hc00".U) {
        readData  := mcycle(31, 0)
        readValid := true.B
      }
      is("hc80".U) {
        readData  := mcycle(63, 32)
        readValid := true.B
      }
      is("hc01".U) {
        readData  := 0.U
        readValid := true.B
      }
      is("hc81".U) {
        readData  := 0.U
        readValid := true.B
      }
      is("hc02".U) {
        readData  := minstret(31, 0)
        readValid := true.B
      }
      is("hc82".U) {
        readData  := minstret(63, 32)
        readValid := true.B
      }
      is("hf11".U) {
        readData  := 0.U
        readValid := true.B
      }
      is("hf12".U) {
        readData  := 0.U
        readValid := true.B
      }
      is("hf13".U) {
        readData  := 0.U
        readValid := true.B
      }
      is("hf14".U) {
        readData  := 0.U
        readValid := true.B
      }
    }
  }

  io.readData  := readData
  io.readValid := readValid
  io.readWrite := readWrite

  val nextMcycle   = WireDefault(mcycle + 1.U)
  val nextMinstret = WireDefault(
    minstret + io.instRetire,
  )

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
      is("h300".U) {
        mstatusReg := (io.write.bits.data & "h00000088".U) | "h00001800".U
      }
      is("h301".U) {}
      is("h302".U) {}
      is("h303".U) {}
      is("h304".U) {
        mieReg := io.write.bits.data & "h00000888".U
      }
      is("h305".U) {
        val mode = Mux(io.write.bits.data(1, 0) === 1.U, 1.U(2.W), 0.U(2.W))
        mtvecReg := Cat(io.write.bits.data(31, 2), mode)
      }
      is("h306".U) {}
      is("h310".U) {}
      is("h320".U) {}
      is("h340".U)(mscratch  := io.write.bits.data)
      is("h341".U)(mepcReg   := io.write.bits.data & "hfffffffe".U)
      is("h342".U)(mcauseReg := io.write.bits.data)
      is("h343".U)(mtvalReg  := io.write.bits.data)
      is("h344".U) {}
      is("hb00".U) {
        nextMcycle := Cat(mcycle(63, 32), io.write.bits.data)
      }
      is("hb80".U) {
        nextMcycle := Cat(io.write.bits.data, mcycle(31, 0))
      }
      is("hb02".U) {
        nextMinstret := Cat(minstret(63, 32), io.write.bits.data)
      }
      is("hb82".U) {
        nextMinstret := Cat(io.write.bits.data, minstret(31, 0))
      }
    }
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
}
