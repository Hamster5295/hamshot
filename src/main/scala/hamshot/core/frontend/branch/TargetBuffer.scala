package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters

class TargetBufferEntry(implicit p: HamshotParameters[_]) extends Bundle {
  val tag      = UInt(p.Branch.TargetBuf.TagWidth.W)
  val target   = UInt(32.W)
  val isCond   = Bool()
  val isJal    = Bool()
  val isJalr   = Bool()
  val isReturn = Bool()
}

class TargetBufferIO(implicit p: HamshotParameters[_]) extends Bundle {
  val query  = Input(Vec(3, new BpuQuery))
  val hit    = Output(Vec(3, Bool()))
  val entry  = Output(Vec(3, new TargetBufferEntry))
  val update = Input(Valid(new BpuUpdate))
}

/** Branch target buffer with combinational queries and delayed updates. */
class TargetBuffer(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new TargetBufferIO)

  private val param   = p.Branch.TargetBuf
  private val entries = Mem(param.Depth, new TargetBufferEntry)
  private val valid   = RegInit(VecInit(Seq.fill(param.Depth)(false.B)))

  private def indexOf(pc: UInt): UInt = pc(param.IndexWidth, 1)
  private def tagOf(pc:   UInt): UInt = pc(31, param.IndexWidth + 1)

  for (i <- 0 until 3) {
    val pc    = io.query(i).pc
    val idx   = indexOf(pc)
    val entry = entries.read(idx)
    io.hit(i)   := valid(idx) && entry.tag === tagOf(pc)
    io.entry(i) := entry
  }

  // Tags/targets are updated one cycle after a control-flow instruction
  // resolves, keeping the resolve/target path off the RAM write port.
  val updValid  = RegInit(false.B)
  val updPc     = RegInit(0.U(32.W))
  val updTarget = RegInit(0.U(32.W))
  val updIsCond = RegInit(false.B)
  val updIsJal  = RegInit(false.B)
  val updIsJalr = RegInit(false.B)
  val updIsRet  = RegInit(false.B)
  updValid := io.update.valid
  when(io.update.valid) {
    updPc     := io.update.bits.pc
    updTarget := io.update.bits.target
    updIsCond := io.update.bits.isBranch
    updIsJal  := !io.update.bits.isBranch && !io.update.bits.isIndirect
    updIsJalr := io.update.bits.isIndirect
    updIsRet  := io.update.bits.isReturn
  }
  when(updValid) {
    val writeIdx  = indexOf(updPc)
    val writeData = Wire(new TargetBufferEntry)
    writeData.tag      := tagOf(updPc)
    writeData.target   := updTarget
    writeData.isCond   := updIsCond
    writeData.isJal    := updIsJal
    writeData.isJalr   := updIsJalr
    writeData.isReturn := updIsRet
    entries.write(writeIdx, writeData)
    valid(writeIdx) := true.B
  }
}
