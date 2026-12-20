package hamshot.core.control

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.core.rob.Completion
import hamshot.core.rob.RobConfig

/** Override payload for serialized SYSTEM/CSR slot-0 execution. */
class SerialExec0 extends Bundle {
  val valid  = Bool()
  val taken  = Bool()
  val idx    = UInt(RobConfig.IdxWidth.W)
  val nextPc = UInt(32.W)
}

class CompletionUnitIO(implicit p: HamshotParameter) extends Bundle {
  val exuComp       = Input(Vec(2, new Completion))
  val exuBypassComp = Input(new Completion)
  val exuMulComp    = Input(Valid(new Completion))
  val lsuComp       = Input(new Completion)
  val atomicComp    = Input(new Completion)
  val csrComp       = Input(new Completion)
  val sysExcComp    = Input(new Completion)
  val serialExec0   = Input(new SerialExec0)

  val asyncResp    = Input(Bool())
  val asyncPd      = Input(UInt(p.PhysWidth.W))
  val csrDeliver   = Input(Bool())
  val csrPendingPd = Input(UInt(p.PhysWidth.W))

  val comp       = Output(Vec(4, new Completion))
  val wakeComp2  = Output(Valid(UInt(p.PhysWidth.W)))
  val wakeSerial = Output(Valid(UInt(p.PhysWidth.W)))
  val directWake = Output(Valid(UInt(p.PhysWidth.W)))
}

/** Aggregates ROB completion ports and produces issue/wake vectors. */
class CompletionUnit(implicit p: HamshotParameter) extends Module {
  val io = IO(new CompletionUnitIO)

  private val comp = Wire(Vec(4, new Completion))
  comp(0) := io.exuComp(0)
  when(io.serialExec0.valid) {
    comp(0).valid      := true.B
    comp(0).taken      := Mux(io.serialExec0.taken, true.B, io.exuComp(0).taken)
    comp(0).idx        := io.serialExec0.idx
    comp(0).pd         := 0.U
    comp(0).nextPc     := io.serialExec0.nextPc
    comp(0).predTarget := false.B
  }
  comp(1) := io.exuComp(1)

  private val comp2Sources = VecInit(
    io.csrComp,
    io.sysExcComp,
    io.atomicComp,
    io.lsuComp,
    io.exuMulComp.bits,
  )
  private val comp2Sel = VecInit(comp2Sources.map(_.valid))
  if (p.Sim) assert(PopCount(comp2Sel) <= 1.U)
  comp(2) := Mux1H(comp2Sel, comp2Sources)
  comp(3) := io.exuBypassComp
  io.comp := comp

  // Only load and multiply completions can wake a younger instruction in the
  // issue queue; serial CSR/system/atomic completions never share the window
  // with a younger waiter and stay off the wake/issue timing cone.
  private val wakeComp2Cand = VecInit(io.lsuComp, io.exuMulComp.bits)
  private val wakeComp2Ok   = VecInit(wakeComp2Cand.map(c =>
    c.valid && !c.exc && c.pd.orR,
  ))
  io.wakeComp2.valid := wakeComp2Ok.asUInt.orR
  io.wakeComp2.bits  := Mux1H(wakeComp2Ok, wakeComp2Cand.map(_.pd))

  private val wakeSerialCand = VecInit(io.csrComp, io.sysExcComp, io.atomicComp)
  private val wakeSerialOk   = VecInit(wakeSerialCand.map(c =>
    c.valid && !c.exc && c.pd.orR,
  ))
  io.wakeSerial.valid := wakeSerialOk.asUInt.orR
  io.wakeSerial.bits  := Mux1H(wakeSerialOk, wakeSerialCand.map(_.pd))

  io.directWake.valid := io.asyncResp || io.csrDeliver
  io.directWake.bits  := Mux(io.asyncResp, io.asyncPd, io.csrPendingPd)
}
