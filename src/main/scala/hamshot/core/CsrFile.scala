package hamshot.core

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.Priv
import hamshot.isa.TrapCause

object CsrAddr {
  val Fflags        = "h001".U(12.W)
  val Frm           = "h002".U(12.W)
  val Fcsr          = "h003".U(12.W)
  val Sstatus       = "h100".U(12.W)
  val Sie           = "h104".U(12.W)
  val Stvec         = "h105".U(12.W)
  val Scounteren    = "h106".U(12.W)
  val Senvcfg       = "h10a".U(12.W)
  val Senvcfgh      = "h11a".U(12.W)
  val Sscratch      = "h140".U(12.W)
  val Sepc          = "h141".U(12.W)
  val Scause        = "h142".U(12.W)
  val Stval         = "h143".U(12.W)
  val Sip           = "h144".U(12.W)
  val Satp          = "h180".U(12.W)
  val Mstatus       = "h300".U(12.W)
  val Misa          = "h301".U(12.W)
  val Medeleg       = "h302".U(12.W)
  val Mideleg       = "h303".U(12.W)
  val Mie           = "h304".U(12.W)
  val Mtvec         = "h305".U(12.W)
  val Mcounteren    = "h306".U(12.W)
  val Menvcfg       = "h30a".U(12.W)
  val Menvcfgh      = "h31a".U(12.W)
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
  val software           = Bool()
  val timer              = Bool()
  val external           = Bool()
  val supervisorExternal = Bool()
}

class CsrState extends Bundle {
  val mstatus  = UInt(32.W)
  val misa     = UInt(32.W)
  val medeleg  = UInt(32.W)
  val mideleg  = UInt(32.W)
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
  val priv     = UInt(2.W)
  val stvec    = UInt(32.W)
  val sscratch = UInt(32.W)
  val sepc     = UInt(32.W)
  val scause   = UInt(32.W)
  val stval    = UInt(32.W)
  val satp     = UInt(32.W)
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
  val sret   = Input(Bool())
  val sretPc = Output(UInt(32.W))

  val hartId     = Input(UInt(32.W))
  val interrupts = Input(new InterruptInputs)
  val irq        = Output(Valid(UInt(6.W)))

  val frm     = Output(UInt(3.W))
  val fpFlags = Input(Valid(UInt(5.W)))
  val fpDirty = Input(Bool())

  val instRetire = Input(UInt(2.W))

  val state = Output(new CsrState)
}

/**
  * Machine/supervisor CSR file and interrupt controller.
  *
  * `readData`/`readValid`/`readWrite` are combinational from `readAddr`.
  * State updates happen on the rising edge with priority trap > mret/sret > CSR
  * write. `trapPc` selects between `mtvec` and `stvec` using the current
  * privilege and the `medeleg`/`mideleg` delegation bits. `irq` reports the
  * highest-priority pending and enabled interrupt, routed according to
  * `mideleg`. Counter CSRs increment every cycle/retirement and are not
  * timing-comparable with an external reference model.
  */
class CsrFile(implicit p: HamshotParameter) extends Module {
  val io = IO(new CsrFileIO)

  val misaValue =
    if (p.ExtF) "h40141125".U(32.W) else "h40141105".U(32.W)

  // Raw mstatus storage contains only writable state bits; SD is derived from
  // FS on read. Reset value matches RISC-V with U-mode implemented (MPP=U).
  val mstatusReg    = RegInit(0.U(32.W))
  val privReg       = RegInit(Priv.M)
  val medelegReg    = RegInit(0.U(32.W))
  val midelegReg    = RegInit(0.U(32.W))
  val mtvecReg      = RegInit(0.U(32.W))
  val stvecReg      = RegInit(0.U(32.W))
  val mscratch      = RegInit(0.U(32.W))
  val sscratch      = RegInit(0.U(32.W))
  val mepcReg       = RegInit(0.U(32.W))
  val sepcReg       = RegInit(0.U(32.W))
  val mcauseReg     = RegInit(0.U(32.W))
  val scauseReg     = RegInit(0.U(32.W))
  val mtvalReg      = RegInit(0.U(32.W))
  val stvalReg      = RegInit(0.U(32.W))
  val mieReg        = RegInit(0.U(32.W))
  val mcounterenReg = RegInit(0.U(32.W))
  val scounterenReg = RegInit(0.U(32.W))
  val menvcfgReg    = RegInit(0.U(32.W))
  val menvcfghReg   = RegInit(0.U(32.W))
  val senvcfgReg    = RegInit(0.U(32.W))
  val senvcfghReg   = RegInit(0.U(32.W))
  val timeReg       = RegInit(0.U(64.W))
  val satpReg       = RegInit(0.U(32.W))
  val ssipReg       = RegInit(false.B)
  val stipReg       = RegInit(false.B)
  val seipSoftReg   = RegInit(false.B)
  val mcycle        = RegInit(0.U(64.W))
  val minstret      = RegInit(0.U(64.W))
  val fflagsReg     = RegInit(0.U(5.W))
  val frmReg        = RegInit(0.U(3.W))

  io.frm := frmReg

  val mstatusFS = mstatusReg(14, 13)
  val mstatusSD = mstatusFS === 3.U
  val mstatus   = mstatusReg |
    Mux(mstatusSD, "h80000000".U, 0.U)
  val sstatus = mstatus & "h800c6162".U

  val seip = io.interrupts.supervisorExternal || seipSoftReg
  val mip  = Cat(
    0.U(20.W),
    io.interrupts.external,
    0.U(1.W),
    seip,
    0.U(1.W),
    io.interrupts.timer,
    0.U(1.W),
    stipReg,
    0.U(1.W),
    io.interrupts.software,
    0.U(1.W),
    ssipReg,
    0.U(1.W),
  )
  val pending = mip & mieReg & "h00000aaa".U

  val privM            = privReg === Priv.M
  val privS            = privReg === Priv.S
  val globalM          = privM && mstatus(3)
  val mInterruptEnable = !privM || mstatus(3)
  val sInterruptEnable = !privS || mstatus(1)

  def supervisorIrqPending(bit: Int): Bool = {
    val delegated = midelegReg(bit)
    val enabled   = Mux(delegated, !privM && sInterruptEnable, mInterruptEnable)
    pending(bit) && enabled
  }

  val irqMei   = pending(11) && mInterruptEnable
  val irqMsi   = pending(3) && mInterruptEnable
  val irqMti   = pending(7) && mInterruptEnable
  val irqSei   = supervisorIrqPending(9)
  val irqSsi   = supervisorIrqPending(1)
  val irqSti   = supervisorIrqPending(5)
  val irqValid = irqMei || irqMsi || irqMti || irqSei || irqSsi || irqSti
  val irqBits  = Mux(
    irqMei,
    11.U,
    Mux(
      irqMsi,
      3.U,
      Mux(
        irqMti,
        7.U,
        Mux(irqSei, 9.U, Mux(irqSsi, 1.U, Mux(irqSti, 5.U, 0.U))),
      ),
    ),
  )
  // Register the arbitrated interrupt request. This removes privilege/delegation
  // decode from the same-cycle trap/issue cone; interrupt recognition latency
  // increases by one cycle, which is architectural margin between instructions.
  val irqValidReg = RegInit(false.B)
  val irqBitsReg  = RegInit(0.U(6.W))
  // Drop the registered request on the trap edge so a stale interrupt cannot
  // be accepted again in the first handler cycle before MIE is re-evaluated.
  irqValidReg  := irqValid && !io.trap.valid
  irqBitsReg   := irqBits
  io.irq.valid := irqValidReg
  io.irq.bits  := irqBitsReg

  def tvecPc(reg: UInt): UInt = {
    val base = Cat(reg(31, 2), "b00".U(2.W))
    val vec  = base + Cat(io.trap.bits.cause, "b00".U(2.W))
    Mux(io.trap.bits.interrupt && reg(1, 0) === 1.U, vec, base)
  }
  val trapDelegBit = Mux(
    io.trap.bits.interrupt,
    (midelegReg >> io.trap.bits.cause)(0),
    (medelegReg >> io.trap.bits.cause)(0),
  )
  val trapToS = privReg =/= Priv.M && trapDelegBit
  io.trapPc := Mux(trapToS, tvecPc(stvecReg), tvecPc(mtvecReg))
  io.mretPc := mepcReg
  io.sretPc := sepcReg

  val readData  = WireDefault(0.U(32.W))
  val readValid = WireDefault(false.B)
  val readWrite = WireDefault(false.B)

  val isHpmEvent   = (io.readAddr >= "h323".U) && (io.readAddr <= "h33f".U)
  val isHpmCounter = ((io.readAddr >= "hb03".U) && (io.readAddr <= "hb1f".U)) ||
    ((io.readAddr >= "hb83".U) && (io.readAddr <= "hb9f".U))
  val isCounterCsr =
    (io.readAddr === CsrAddr.Cycle) ||
      (io.readAddr === CsrAddr.Cycleh) ||
      (io.readAddr === CsrAddr.Time) ||
      (io.readAddr === CsrAddr.Timeh) ||
      (io.readAddr === CsrAddr.Instret) ||
      (io.readAddr === CsrAddr.Instreth)
  val counterIdx = io.readAddr(2, 0)
  val counterBit = Mux(
    counterIdx === 0.U,
    mcounterenReg(0),
    Mux(counterIdx === 1.U, mcounterenReg(1), mcounterenReg(2)),
  )
  val scounterBit = Mux(
    counterIdx === 0.U,
    scounterenReg(0),
    Mux(counterIdx === 1.U, scounterenReg(1), scounterenReg(2)),
  )
  val counterAccessOk =
    (!isCounterCsr) ||
      ((privReg === Priv.M || counterBit) &&
        (privReg =/= Priv.U || scounterBit))
  val addrPrivOk  = privReg >= io.readAddr(9, 8)
  val satpBlocked = io.readAddr === CsrAddr.Satp && privS && mstatus(20)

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
      is(CsrAddr.Sstatus) {
        readData  := sstatus
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Sie) {
        readData  := mieReg & midelegReg & "h00000222".U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Stvec) {
        readData  := stvecReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Scounteren) {
        readData  := scounterenReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Senvcfg) {
        readData  := senvcfgReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Senvcfgh) {
        readData  := senvcfghReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Sscratch) {
        readData  := sscratch
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Sepc) {
        readData  := sepcReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Scause) {
        readData  := scauseReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Stval) {
        readData  := stvalReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Sip) {
        readData  := mip & midelegReg & "h00000222".U
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Satp) {
        readData  := satpReg
        readValid := true.B
        readWrite := true.B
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
        readData  := medelegReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Mideleg) {
        readData  := midelegReg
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
        readData  := mcounterenReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Menvcfg) {
        readData  := menvcfgReg
        readValid := true.B
        readWrite := true.B
      }
      is(CsrAddr.Menvcfgh) {
        readData  := menvcfghReg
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
        readData  := timeReg(31, 0)
        readValid := true.B
      }
      is(CsrAddr.Timeh) {
        readData  := timeReg(63, 32)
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
        readData  := io.hartId
        readValid := true.B
      }
    }
  }

  io.readData  := readData
  io.readValid := readValid && addrPrivOk && !satpBlocked && counterAccessOk
  io.readWrite := readWrite && addrPrivOk && !satpBlocked && counterAccessOk

  val nextMcycle     = WireDefault(mcycle + 1.U)
  val minstretPlus1  = minstret + 1.U
  val minstretPlus2  = minstret + 2.U
  val minstretRetire = Mux(
    io.instRetire(1),
    minstretPlus2,
    Mux(io.instRetire(0), minstretPlus1, minstret),
  )
  val nextMinstret = WireDefault(minstretRetire)

  def legalizeMpp(mpp: UInt): UInt =
    Mux(mpp === 3.U, 3.U, Mux(mpp === 1.U, 1.U, 0.U))

  when(io.trap.valid) {
    val old = mstatusReg
    when(trapToS) {
      val oldSie = old(1)
      mstatusReg :=
        ((old & ~"h00000122".U(32.W)) |
          Mux(oldSie, "h00000020".U, 0.U) |
          Mux(privReg(0), "h00000100".U, 0.U))
      sepcReg   := io.trap.bits.pc & "hfffffffe".U
      scauseReg := Cat(io.trap.bits.interrupt, 0.U(25.W), io.trap.bits.cause)
      stvalReg  := Mux(io.trap.bits.interrupt, 0.U, io.trap.bits.tval)
      privReg   := Priv.S
    }.otherwise {
      val oldMie = old(3)
      mstatusReg :=
        ((old & ~"h00001888".U(32.W)) |
          Mux(oldMie, "h00000080".U, 0.U) |
          (privReg << 11))
      mepcReg   := io.trap.bits.pc & "hfffffffe".U
      mcauseReg := Cat(io.trap.bits.interrupt, 0.U(25.W), io.trap.bits.cause)
      mtvalReg  := Mux(io.trap.bits.interrupt, 0.U, io.trap.bits.tval)
      privReg   := Priv.M
    }
  }.elsewhen(io.mret) {
    val old     = mstatusReg
    val mpp     = legalizeMpp(old(12, 11))
    val oldMpie = old(7)
    val base    = (old & ~"h00001888".U(32.W)) |
      Mux(oldMpie, "h00000008".U, 0.U) | "h00000080".U
    mstatusReg := Mux(mpp === Priv.M, base, base & ~"h00020000".U(32.W))
    privReg    := mpp
  }.elsewhen(io.sret) {
    val old     = mstatusReg
    val oldSpie = old(5)
    mstatusReg :=
      (((old & ~"h00000122".U(32.W)) |
        Mux(oldSpie, "h00000002".U, 0.U) | "h00000020".U) &
        ~"h00020000".U(32.W))
    privReg := Mux(old(8), Priv.S, Priv.U)
  }.elsewhen(io.write.valid) {
    val wdata = io.write.bits.data
    switch(io.write.bits.addr) {
      is(CsrAddr.Fflags) {
        fflagsReg := wdata(4, 0)
      }
      is(CsrAddr.Frm) {
        frmReg := wdata(2, 0)
      }
      is(CsrAddr.Fcsr) {
        frmReg    := wdata(7, 5)
        fflagsReg := wdata(4, 0)
      }
      is(CsrAddr.Sstatus) {
        mstatusReg :=
          (mstatusReg & ~"h000c6122".U(32.W)) | (wdata & "h000c6122".U)
      }
      is(CsrAddr.Sie) {
        val mask = midelegReg & "h00000222".U
        mieReg := (mieReg & ~mask) | (wdata & mask)
      }
      is(CsrAddr.Stvec) {
        val mode = Mux(wdata(1, 0) === 1.U, 1.U(2.W), 0.U(2.W))
        stvecReg := Cat(wdata(31, 2), mode)
      }
      is(CsrAddr.Scounteren) {
        scounterenReg := wdata & "h00000007".U
      }
      is(CsrAddr.Senvcfg) {
        senvcfgReg := wdata & "h00000001".U
      }
      is(CsrAddr.Senvcfgh) {
        senvcfghReg := wdata
      }
      is(CsrAddr.Sscratch) {
        sscratch := wdata
      }
      is(CsrAddr.Sepc) {
        sepcReg := wdata & "hfffffffe".U
      }
      is(CsrAddr.Scause) {
        scauseReg := wdata
      }
      is(CsrAddr.Stval) {
        stvalReg := wdata
      }
      is(CsrAddr.Sip) {
        when(midelegReg(1)) {
          ssipReg := wdata(1)
        }
      }
      is(CsrAddr.Satp) {
        satpReg := wdata
      }
      is(CsrAddr.Mstatus) {
        val mpp = legalizeMpp(wdata(12, 11))
        mstatusReg :=
          ((wdata & "h007e79aa".U) & ~"h00001800".U(32.W)) | (mpp << 11)
      }
      is(CsrAddr.Misa) {}
      is(CsrAddr.Medeleg) {
        medelegReg := wdata & "h0000b3ff".U
      }
      is(CsrAddr.Mideleg) {
        midelegReg := wdata & "h00000222".U
      }
      is(CsrAddr.Mie) {
        mieReg := wdata & "h00000aaa".U
      }
      is(CsrAddr.Mtvec) {
        val mode = Mux(wdata(1, 0) === 1.U, 1.U(2.W), 0.U(2.W))
        mtvecReg := Cat(wdata(31, 2), mode)
      }
      is(CsrAddr.Mcounteren) {
        mcounterenReg := wdata & "h00000007".U
      }
      is(CsrAddr.Menvcfg) {
        menvcfgReg := wdata & "h00000001".U
      }
      is(CsrAddr.Menvcfgh) {
        menvcfghReg := wdata
      }
      is(CsrAddr.Mstatush) {}
      is(CsrAddr.Mcountinhibit) {}
      is(CsrAddr.Mscratch)(mscratch := wdata)
      is(CsrAddr.Mepc)(mepcReg      := wdata & "hfffffffe".U)
      is(CsrAddr.Mcause)(mcauseReg  := wdata)
      is(CsrAddr.Mtval)(mtvalReg    := wdata)
      is(CsrAddr.Mip) {
        ssipReg     := wdata(1)
        stipReg     := wdata(5)
        seipSoftReg := wdata(9)
      }
      is(CsrAddr.Mcycle) {
        nextMcycle := Cat(mcycle(63, 32), wdata)
      }
      is(CsrAddr.Mcycleh) {
        nextMcycle := Cat(wdata, mcycle(31, 0))
      }
      is(CsrAddr.Minstret) {
        nextMinstret := Cat(minstret(63, 32), wdata)
      }
      is(CsrAddr.Minstreth) {
        nextMinstret := Cat(wdata, minstret(31, 0))
      }
    }
  }

  when(!io.trap.valid && !io.mret && !io.sret && !io.write.valid &&
    io.fpDirty && mstatusFS =/= 0.U) {
    mstatusReg := (mstatusReg & "hffff9fff".U) | "h00006000".U
  }

  when(io.fpFlags.valid) {
    fflagsReg := fflagsReg | io.fpFlags.bits
  }

  mcycle   := nextMcycle
  minstret := nextMinstret
  timeReg  := timeReg + 1.U

  io.state.mstatus  := mstatus
  io.state.misa     := misaValue
  io.state.medeleg  := medelegReg
  io.state.mideleg  := midelegReg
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
  io.state.priv     := privReg
  io.state.stvec    := stvecReg
  io.state.sscratch := sscratch
  io.state.sepc     := sepcReg
  io.state.scause   := scauseReg
  io.state.stval    := stvalReg
  io.state.satp     := satpReg
}
