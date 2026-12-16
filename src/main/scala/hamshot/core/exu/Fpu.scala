package hamshot.core.exu

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa.FpOp
import harith.fp._

class FpuReq extends Bundle {
  val op   = FpOp()
  val src1 = UInt(32.W)
  val src2 = UInt(32.W)
  val src3 = UInt(32.W)
  val rm   = UInt(3.W)
}

class FpuResp extends Bundle {
  val result = UInt(32.W)
  val fflags = UInt(5.W)
}

class FpuIO extends Bundle {
  val req   = Flipped(Decoupled(new FpuReq))
  val resp  = Decoupled(new FpuResp)
  val flush = Input(Bool())
}

/**
  * Single-precision RISC-V F extension execution unit.
  *
  * Only one operation is kept in flight at a time. Multiply uses a
  * configurable harith pipeline, and divide/square root use harith's iterative
  * handshaked units. Add/sub and FMA use local correctly rounded helpers
  * ([[FpAlu]]) to avoid the rounding limitations of the generic harith add/FMA
  * wrappers. The response holds result and the five IEEE exception flags.
  */
class Fpu(implicit p: HamshotParameter) extends Module {
  val io = IO(new FpuIO)

  private val fmt          = FpFormat.Fp32
  private val policy       = FpPolicy()
  private val signMask     = "h80000000".U(32.W)
  private val canonicalNaN = "h7fc00000".U(32.W)

  private def isSNaN(bits: UInt): Bool =
    bits(30, 23) === 255.U && !bits(22) && bits(21, 0) =/= 0.U

  val mulUnit = Module(
    new FpPipelinedMul(fmt, fmt, fmt, p.Fpu.MulStages, policy),
  )
  val divUnit  = Module(new FpRestoringDiv(fmt, fmt, fmt, policy))
  val sqrtUnit = Module(new FpRestoringSqrt(fmt, fmt, policy))

  val sIdle = 0.U(2.W)
  val sWait = 1.U(2.W)
  val sDiv  = 2.U(2.W)
  val sSqrt = 3.U(2.W)
  val state = RegInit(sIdle)

  val opReg   = RegInit(0.U.asTypeOf(FpOp()))
  val src1Reg = RegInit(0.U(32.W))
  val src2Reg = RegInit(0.U(32.W))
  val src3Reg = RegInit(0.U(32.W))
  val rmReg   = RegInit(0.U(3.W))
  val cnt     = RegInit(0.U(8.W))

  val respValidReg = RegInit(false.B)
  val respDataReg  = RegInit(0.U(32.W))
  val respFlagsReg = RegInit(0.U(5.W))

  val fmaNegA = opReg === FpOp.fnmsub || opReg === FpOp.fnmadd
  val fmaNegC = opReg === FpOp.fmsub || opReg === FpOp.fnmadd

  mulUnit.io.src1 := src1Reg
  mulUnit.io.src2 := src2Reg
  mulUnit.io.rm   := rmReg

  val addPipe = Module(new FpAddSubPipe)
  addPipe.io.src1  := src1Reg
  addPipe.io.src2  := src2Reg
  addPipe.io.isSub := opReg === FpOp.sub
  addPipe.io.rm    := rmReg

  val fmaPipe = Module(new FpFmaPipe)
  fmaPipe.io.a  := Mux(fmaNegA, src1Reg ^ signMask, src1Reg)
  fmaPipe.io.b  := src2Reg
  fmaPipe.io.c  := Mux(fmaNegC, src3Reg ^ signMask, src3Reg)
  fmaPipe.io.rm := rmReg

  val miscPipe = Module(new FpMiscPipe)
  miscPipe.io.op   := opReg
  miscPipe.io.src1 := src1Reg
  miscPipe.io.rm   := rmReg

  def isFmaOp(op: FpOp.Type): Bool =
    op === FpOp.fmadd || op === FpOp.fmsub ||
      op === FpOp.fnmsub || op === FpOp.fnmadd

  val reqOp      = io.req.bits.op
  val childReady = Mux(
    reqOp === FpOp.div,
    divUnit.io.in.ready,
    Mux(reqOp === FpOp.sqrt, sqrtUnit.io.in.ready, true.B),
  )
  io.req.ready := state === sIdle && !respValidReg && !io.flush && childReady
  val reqFire = io.req.valid && io.req.ready

  divUnit.io.in.valid     := reqFire && reqOp === FpOp.div
  divUnit.io.in.bits.src1 := io.req.bits.src1
  divUnit.io.in.bits.src2 := io.req.bits.src2
  divUnit.io.in.bits.rm   := io.req.bits.rm
  divUnit.io.flush        := io.flush

  sqrtUnit.io.in.valid    := reqFire && reqOp === FpOp.sqrt
  sqrtUnit.io.in.bits.src := io.req.bits.src1
  sqrtUnit.io.in.bits.rm  := io.req.bits.rm
  sqrtUnit.io.flush       := io.flush

  // --- custom combinational operations ---
  val b1    = src1Reg
  val b2    = src2Reg
  val sgn1  = b1(31)
  val sgn2  = b2(31)
  val exp1  = b1(30, 23)
  val exp2  = b2(30, 23)
  val frac1 = b1(22, 0)
  val frac2 = b2(22, 0)
  val nan1  = exp1 === 255.U && frac1 =/= 0.U
  val nan2  = exp2 === 255.U && frac2 =/= 0.U
  val inf1  = exp1 === 255.U && frac1 === 0.U
  val inf2  = exp2 === 255.U && frac2 === 0.U
  val zero1 = exp1 === 0.U && frac1 === 0.U
  val zero2 = exp2 === 0.U && frac2 === 0.U
  val snan1 = nan1 && !frac1(22)
  val snan2 = nan2 && !frac2(22)

  val oneNaN = nan1 =/= nan2
  val mag1   = b1(30, 0)
  val mag2   = b2(30, 0)
  val magLt  = Mux(
    sgn1 =/= sgn2,
    sgn1,
    Mux(!sgn1, mag1 < mag2, mag1 > mag2),
  )
  val bothZero    = zero1 && zero2
  val valuesEqual = Mux(
    bothZero,
    true.B,
    !nan1 && !nan2 && sgn1 === sgn2 && mag1 === mag2,
  )
  val lessThan = !nan1 && !nan2 && !bothZero && magLt

  val fminmaxResult = WireDefault(canonicalNaN)
  when(!nan1 && !nan2) {
    when(bothZero) {
      val minSign = sgn1 || sgn2
      val maxSign = sgn1 && sgn2
      fminmaxResult := Cat(
        Mux(opReg === FpOp.min, minSign, maxSign),
        0.U(31.W),
      )
    }.elsewhen(opReg === FpOp.min) {
      fminmaxResult := Mux(lessThan, b1, b2)
    }.otherwise {
      fminmaxResult := Mux(lessThan, b2, b1)
    }
  }.elsewhen(oneNaN) {
    fminmaxResult := Mux(nan1, b2, b1)
  }
  val fminmaxNV = snan1 || snan2

  val compareResult = WireDefault(0.U(32.W))
  val compareNV     = WireDefault(false.B)
  when(opReg === FpOp.eq) {
    compareResult := Mux(valuesEqual, 1.U, 0.U)
    compareNV     := snan1 || snan2
  }.elsewhen(opReg === FpOp.lt) {
    compareResult := Mux(lessThan, 1.U, 0.U)
    compareNV     := nan1 || nan2
  }.otherwise {
    compareResult := Mux(lessThan || valuesEqual, 1.U, 0.U)
    compareNV     := nan1 || nan2
  }

  val fclassMask = WireDefault(0.U(32.W))
  when(!nan1) {
    when(inf1) {
      fclassMask := Mux(sgn1, 1.U << 0, 1.U << 7)
    }.elsewhen(zero1) {
      fclassMask := Mux(sgn1, 1.U << 3, 1.U << 4)
    }.elsewhen(exp1 === 0.U) {
      fclassMask := Mux(sgn1, 1.U << 2, 1.U << 5)
    }.otherwise {
      fclassMask := Mux(sgn1, 1.U << 1, 1.U << 6)
    }
  }.otherwise {
    fclassMask := Mux(snan1, 1.U << 8, 1.U << 9)
  }

  val miscResult = WireDefault(0.U(32.W))
  val miscFlags  = WireDefault(0.U(5.W))

  switch(opReg) {
    is(FpOp.sgnj) {
      miscResult := Cat(b2(31), b1(30, 0))
    }
    is(FpOp.sgnjn) {
      miscResult := Cat(!b2(31), b1(30, 0))
    }
    is(FpOp.sgnjx) {
      miscResult := Cat(b1(31) ^ b2(31), b1(30, 0))
    }
    is(FpOp.min, FpOp.max) {
      miscResult := fminmaxResult
      miscFlags  := Cat(fminmaxNV, 0.U(4.W))
    }
    is(FpOp.eq, FpOp.lt, FpOp.le) {
      miscResult := compareResult
      miscFlags  := Cat(compareNV, 0.U(4.W))
    }
    is(FpOp.fclass) {
      miscResult := fclassMask
    }
    is(FpOp.fmvXW) {
      miscResult := b1
    }
    is(FpOp.fmvWX) {
      miscResult := b1
    }
  }

  val fixedResult = WireDefault(miscResult)
  val fixedFlags  = WireDefault(miscFlags)
  switch(opReg) {
    is(FpOp.add, FpOp.sub) {
      fixedResult := addPipe.io.result
      fixedFlags  := addPipe.io.flags
    }
    is(FpOp.mul) {
      fixedResult := mulUnit.io.output
      val mulNV = mulUnit.io.fflags.nv || isSNaN(src1Reg) || isSNaN(src2Reg)
      val mulNX = mulUnit.io.fflags.nx || mulUnit.io.fflags.of
      fixedFlags := Cat(
        mulNV,
        mulUnit.io.fflags.dz,
        mulUnit.io.fflags.of,
        mulUnit.io.fflags.uf,
        mulNX,
      )
    }
    is(FpOp.fmadd, FpOp.fmsub, FpOp.fnmsub, FpOp.fnmadd) {
      fixedResult := fmaPipe.io.result
      fixedFlags  := fmaPipe.io.flags
    }
    is(FpOp.fcvtW, FpOp.fcvtWU, FpOp.fcvtSW, FpOp.fcvtSWU) {
      fixedResult := miscPipe.io.result
      fixedFlags  := miscPipe.io.flags
    }
  }

  val reqWaitCycles = MuxLookup(reqOp, 0.U(8.W))(
    Seq(
      FpOp.mul     -> p.Fpu.MulStages.U(8.W),
      FpOp.add     -> FpAddSubPipe.Latency.U(8.W),
      FpOp.sub     -> FpAddSubPipe.Latency.U(8.W),
      FpOp.fmadd   -> FpFmaPipe.Latency.U(8.W),
      FpOp.fmsub   -> FpFmaPipe.Latency.U(8.W),
      FpOp.fnmsub  -> FpFmaPipe.Latency.U(8.W),
      FpOp.fnmadd  -> FpFmaPipe.Latency.U(8.W),
      FpOp.fcvtW   -> FpMiscPipe.Latency.U(8.W),
      FpOp.fcvtWU  -> FpMiscPipe.Latency.U(8.W),
      FpOp.fcvtSW  -> FpMiscPipe.Latency.U(8.W),
      FpOp.fcvtSWU -> FpMiscPipe.Latency.U(8.W),
    ),
  )

  io.resp.valid       := respValidReg
  io.resp.bits.result := respDataReg
  io.resp.bits.fflags := respFlagsReg

  when(io.flush) {
    state        := sIdle
    respValidReg := false.B
  }.otherwise {
    when(io.resp.valid && io.resp.ready) {
      respValidReg := false.B
    }
    when(reqFire) {
      opReg   := io.req.bits.op
      src1Reg := io.req.bits.src1
      src2Reg := io.req.bits.src2
      src3Reg := io.req.bits.src3
      rmReg   := io.req.bits.rm
      when(reqOp === FpOp.div) {
        state := sDiv
      }.elsewhen(reqOp === FpOp.sqrt) {
        state := sSqrt
      }.otherwise {
        state := sWait
        cnt   := reqWaitCycles
      }
    }.elsewhen(state === sWait) {
      when(cnt === 0.U) {
        respValidReg := true.B
        respDataReg  := fixedResult
        respFlagsReg := fixedFlags
        state        := sIdle
      }.otherwise {
        cnt := cnt - 1.U
      }
    }.elsewhen(state === sDiv && divUnit.io.out.valid) {
      val aNan  = src1Reg(30, 23) === 255.U && src1Reg(22, 0) =/= 0.U
      val bNan  = src2Reg(30, 23) === 255.U && src2Reg(22, 0) =/= 0.U
      val aInf  = src1Reg(30, 23) === 255.U && src1Reg(22, 0) === 0.U
      val bInf  = src2Reg(30, 23) === 255.U && src2Reg(22, 0) === 0.U
      val aZero = src1Reg(30, 23) === 0.U && src1Reg(22, 0) === 0.U
      val bZero = src2Reg(30, 23) === 0.U && src2Reg(22, 0) === 0.U
      val divNV = isSNaN(src1Reg) || isSNaN(src2Reg) ||
        (!aNan && !bNan && ((aInf && bInf) || (aZero && bZero)))
      respValidReg := true.B
      respDataReg  := divUnit.io.out.bits.output
      val divDZ = divUnit.io.out.bits.fflags.dz && !aInf && !aNan
      val divNX = divUnit.io.out.bits.fflags.nx || divUnit.io.out.bits.fflags.of
      respFlagsReg := Cat(
        divNV,
        divDZ,
        divUnit.io.out.bits.fflags.of,
        divUnit.io.out.bits.fflags.uf,
        divNX,
      )
      state := sIdle
    }.elsewhen(state === sSqrt && sqrtUnit.io.out.valid) {
      val sqrtNV = sqrtUnit.io.out.bits.fflags.nv || isSNaN(src1Reg)
      respValidReg := true.B
      respDataReg  := sqrtUnit.io.out.bits.output
      val sqrtNX = sqrtUnit.io.out.bits.fflags.nx ||
        sqrtUnit.io.out.bits.fflags.of
      respFlagsReg := Cat(
        sqrtNV,
        sqrtUnit.io.out.bits.fflags.dz,
        sqrtUnit.io.out.bits.fflags.of,
        sqrtUnit.io.out.bits.fflags.uf,
        sqrtNX,
      )
      state := sIdle
    }
  }
}
