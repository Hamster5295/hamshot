package hamshot.core.frontend.branch

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

class BtbEntry(implicit p: HamshotParameter) extends Bundle {
  val tag      = UInt(p.Branch.TargetBuf.TagWidth.W)
  val target   = UInt(32.W)
  val isCond   = Bool()
  val isJal    = Bool()
  val isJalr   = Bool()
  val isReturn = Bool()
}

class BtbIO(implicit p: HamshotParameter) extends Bundle {
  val query  = Input(Vec(3, new BpuQuery))
  val hit    = Output(Vec(3, Bool()))
  val entry  = Output(Vec(3, new BtbEntry))
  val update = Input(Valid(new BpuUpdate))
}

/** Indirect target buffer with combinational queries and delayed updates. */
class Btb(implicit p: HamshotParameter) extends Module {
  val io = IO(new BtbIO)

  private val btbParam = p.Branch.TargetBuf
  private val btb      = Mem(btbParam.Depth, new BtbEntry)
  private val btbValid = RegInit(VecInit(Seq.fill(btbParam.Depth)(false.B)))

  private def btbIndex(pc: UInt): UInt = pc(btbParam.IndexWidth, 1)
  private def btbTag(pc:   UInt): UInt = pc(31, btbParam.IndexWidth + 1)

  for (i <- 0 until 3) {
    val pc      = io.query(i).pc
    val btbIdx  = btbIndex(pc)
    val btEntry = btb.read(btbIdx)
    io.hit(i)   := btbValid(btbIdx) && btEntry.tag === btbTag(pc)
    io.entry(i) := btEntry
  }

  // BTB tags/targets are updated one cycle after a control-flow instruction
  // resolves, keeping the resolve/target path off the RAM write port.
  val btbUpdValid  = RegInit(false.B)
  val btbUpdPc     = RegInit(0.U(32.W))
  val btbUpdTarget = RegInit(0.U(32.W))
  val btbUpdIsCond = RegInit(false.B)
  val btbUpdIsJal  = RegInit(false.B)
  val btbUpdIsJalr = RegInit(false.B)
  val btbUpdIsRet  = RegInit(false.B)
  btbUpdValid := io.update.valid
  when(io.update.valid) {
    btbUpdPc     := io.update.bits.pc
    btbUpdTarget := io.update.bits.target
    btbUpdIsCond := io.update.bits.isBranch
    btbUpdIsJal  :=
      !io.update.bits.isBranch && !io.update.bits.isIndirect
    btbUpdIsJalr := io.update.bits.isIndirect
    btbUpdIsRet  := io.update.bits.isReturn
  }
  when(btbUpdValid) {
    val writeIdx  = btbIndex(btbUpdPc)
    val writeData = Wire(new BtbEntry)
    writeData.tag      := btbTag(btbUpdPc)
    writeData.target   := btbUpdTarget
    writeData.isCond   := btbUpdIsCond
    writeData.isJal    := btbUpdIsJal
    writeData.isJalr   := btbUpdIsJalr
    writeData.isReturn := btbUpdIsRet
    btb.write(writeIdx, writeData)
    btbValid(writeIdx) := true.B
  }
}
