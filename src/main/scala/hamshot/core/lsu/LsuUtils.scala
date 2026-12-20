package hamshot.core.lsu

import chisel3._
import chisel3.util._
import hamshot.utils.CoreUtils

/** Shared combinational helpers for the serialized and pipelined LSUs. */
object LsuUtils {
  def age(idx: UInt, head: UInt): UInt =
    idx - head

  def youngerThan(idx: UInt, head: UInt, refAge: UInt): Bool =
    (idx - head) > refAge

  def youngerThanRef(idx: UInt, head: UInt, ref: UInt): Bool =
    (idx - head) > (ref - head)

  def isAligned(funct3: UInt, effAddr: UInt): Bool =
    Mux(
      funct3(1, 0) === "b01".U,
      effAddr(0) === 0.U,
      Mux(funct3(1, 0) === "b10".U, effAddr(1, 0) === 0.U, true.B),
    )

  def alignInfo(funct3: UInt, effAddr: UInt): (Bool, UInt) = {
    val aligned  = isAligned(funct3, effAddr)
    val byteMask = Mux(
      funct3(1, 0) === "b00".U,
      "b0001".U(4.W) << effAddr(1, 0),
      Mux(
        funct3(1, 0) === "b01".U,
        "b0011".U(4.W) << effAddr(1, 0),
        "b1111".U(4.W),
      ),
    )
    (aligned, byteMask)
  }

  def storeData(raw: UInt, effAddr: UInt): UInt = {
    val shifted = raw << Cat(effAddr(1, 0), 0.U(3.W))
    shifted(31, 0)
  }

  def extractLoad(merged: UInt, eff: UInt, funct3: UInt): UInt = {
    val shifted = merged >> Cat(eff(1, 0), 0.U(3.W))
    MuxLookup(funct3, shifted)(
      Seq(
        "b000".U -> Cat(Fill(24, shifted(7)), shifted(7, 0)),
        "b001".U -> Cat(Fill(16, shifted(15)), shifted(15, 0)),
        "b010".U -> shifted,
        "b100".U -> Cat(0.U(24.W), shifted(7, 0)),
        "b101".U -> Cat(0.U(16.W), shifted(15, 0)),
      ),
    )
  }

  def mergeResponse(rdata: UInt, fwdData: UInt, fwdMask: UInt): UInt =
    CoreUtils.mergeBytes(rdata, fwdData, fwdMask)

  def connectStoreQueue(sq: StoreQueue, io: LsuIO): Unit = {
    sq.io.allocStore        := io.allocStore
    sq.io.head              := io.head
    sq.io.tail              := io.tail
    sq.io.trapValid         := io.trapValid
    sq.io.branchFlush.valid := io.branchFlush.valid
    sq.io.branchFlush.bits  := io.branchFlush.bits.idx
    sq.io.reqIdx            := io.req.bits.idx
    io.storeSpace           := sq.io.storeSpace
    io.headStore            := sq.io.headStore
  }
}
