# Hamshot

Hamster's Shotgun: a 2-issue out-of-order RISC-V processor.

- RV32IMAC[F]_Zicsr_Zifencei_Zicntr
- M/S/U privilege modes
- Sv32 MMU
- L1/L2 Cache


## Architecture

Hamshot uses a dual-issue, out-of-order-issue, in-order-commit pipeline. The
main flow is:

1. 2-wide fetch and decode
2. 2-wide rename and dispatch
3. Out-of-order issue from a 9-entry issue queue
4. Dual core execution
5. In-order commit of up to two instructions per cycle from a 32-entry ROB

- `HamshotCore`: The execution core of Hamshot
- `Hamshot`: `HamshotCore` + `L1Cache` + `Mmu` + `Biu`(Bus Interface)
- `HamshotDual`: 2 x `Hamshot` + `L2Cache`


### Frontend

- The fetch unit uses a 64-bit fetch port with up to four outstanding requests
  and a halfword ring buffer. Two variable-length instructions can be expanded
  and dispatched per cycle.
- Branch prediction uses a two-level TAGE predictor with a bimodal base table,
  two tagged tables with 24/32-bit histories, a 256-entry branch target buffer,
  and a 32-entry return-address stack with per-instruction checkpoints.
- The instruction cache is a 16 KB, 2-way, 32-byte-line L1I with a small L0
  fetch buffer in front of it. It supports combinational tag lookup and
  single-cycle L0 hits, followed by a 2-cycle L1 hit path.
- The decoder generates two dispatch entries per cycle. CSR, system and atomic
  instructions are serialized at the head of the ROB.


### Rename, Issue and ROB

- A 32-entry reorder buffer tracks up to two allocations and two retirements
  per cycle.
- Rename uses a unified integer/FP physical register namespace with speculative
  RAT updates and undo records. The default configuration provides 64 physical
  registers (96 with the F extension).
- The 9-entry issue queue records only tokens and scheduling classes, tracks
  slot-to-slot age relations, and selects up to two ready instructions per
  cycle. Loads, stores, branches and serial operations follow ordering rules at
  issue.
- Completion and wakeup signals are routed through explicit completion ports
  and a dedicated serial/direct wake path.


### Execution

- Two 32-bit ALUs execute integer and branch operations.
- The MDU implements multi-cycle multiply/divide operations, with 32-cycle
  iterative divide/remainder.
- The optional F unit implements single-precision floating point. Multiply
  uses a configurable harith pipeline; divide and square root use iterative
  restoring units; add/sub, FMA, conversions and rounding use local correctly
  rounded helpers with IEEE exception flags.
- Load/store address generation and fast-path load bypass are handled in the
  execute stage before forwarding to the LSU.


### Load/Store and Atomics

- The cache-enabled configuration uses a pipelined LSU with an 8-entry load
  queue, a 4-entry store queue, store-to-load forwarding and an ordered memory
  metadata FIFO.
- A serialized LSU is available for cacheless configurations.
- Atomic operations are executed by a serialized LR/SC/AMO unit with a
  word-addressed reservation. Reservations are invalidated by retiring stores,
  failed SC operations, mispredicts and traps.
- The `DataAccessUnit` arbitrates the ordered data port between the LSU and the
  atomic engine and routes it through the MMU.


### Memory System

- The MMU provides Sv32 translation for instruction and data accesses with an
  8-entry shared TLB and a single page-table walker. Fetch and data accesses
  share the translation path, while the walker uses a separate physical PTW
  port.
- A static PMA map determines cacheability, execute and access permissions.
  Uncached and PMA-faulting accesses use dedicated uncached paths.
- The default L1 instruction and data caches are 16 KB, 2-way, 32-byte-line
  caches. The L1D is write-back/write-allocate by default. In FPGA and
  simulation builds, cache tags and metadata use distributed RAM and the data
  arrays use inferred synchronous memory. In ASIC builds, L1 tag/valid/dirty
  words are packed into 256×42 bit-write SRAM macros, the L1I data array is
  banked into 256-word blocks backed by 256×42 macros, and the L1D data array
  uses a 4096×32 SRAM macro.
- The dual-core configuration (`HamshotDual`) connects private coherent L1
  caches to a shared 32 KB, 4-way, 32-byte-line L2 cache. In this configuration
  the L1D switches to write-through/no-write-allocate and the L2 maintains the
  coherence directory and issues snoop invalidations.
- The BIU supports a normalized simple bus interface and an AXI4 master
  interface, selected at elaboration time through the generic BIU type of
  `Hamshot` and its `BiuParameters`.


### System Control

- `SystemControl` contains the `CsrFile` and handles CSR operations, trap and
  interrupt delegation, `mret`/`sret`, `sfence.vma`, `fence`/`fence.i`, `satp`
  updates and the cache-maintenance handshake.
- `RedirectUnit` registers branch, trap, `mret`/`sret` and pipeline-flush
  redirects and prepares BPU recovery state.
- `SimMonitor` generates the simulation commit trace, architectural state and
  performance statistics when `HamshotParameters.Sim` is enabled.


## PPA

### CoreMark

Measured with `sim/app/coremark` using the default simulation configuration
(`config/sim.toml`, TAGE depth 1024), GCC 15.2.0 with `-O2`, 6000 iterations,
a 100 MHz clock definition, and `PERFORMANCE_RUN=1`. The timed region runs for
11.86 s at 100 MHz and validates (`Correct operation validated`).

**Default**

- Perf       = 5.060 CoreMark/MHz
- IPC        = 1.4584 (full program: 1,729,246,483 instructions / 1,185,716,280 cycles)
- BranchMiss = 2.13% (7,808,958 / 366,399,450)
- L1 cache hit rate = 99.99997% (1,505,356,107 / 1,505,356,524)
- Total ticks = 1,185,689,926 (6000 iterations)


### FPGA

Characteristics were estimated using Xilinx Artix-7 `xc7a200t` with
`config/fpga.toml` and a 100 MHz timing constraint.

**Default**

- Power = 298 mW
- Clock Freq = 100 MHz (timing met, WNS = +0.010 ns, WHS = +0.093 ns)
- Utilization
  - LUT as Logic = 20,367
  - LUT as Memory = 5,140
  - FF  = 8,640
  - BRAM = 8.5
  - DSP = 4


### ASIC

Synthesized with the ICsprout55 v2 (9T) standard-cell PDK using the
`backend/asic` flow and ICS55 ECOS SRAM macros for L1 tag and data storage,
with a 250 MHz clock constraint and no external I/O timing margin.

**Default (single core)**

- Clock Freq = 250 MHz (worst setup slack = +0.0575 ns, TNS = 0.0000 ns)
- Standard-cell area = 1,201,115.16 µm²
- SRAM macro area = 18 × 13,611.52 µm² + 85,005.40 µm² = 330,012.77 µm²
- Total standard-cell + SRAM area = 1,531,127.93 µm²
- Synthesis cells = 306,593 (including 19 SRAM macro instances)
- Power = 0.304 W (OpenSTA per-instance power report stops at a NaN cell; totals are partial)
- SRAM macros
  - L1I/L1D tags: 2 × `ics55_ecos_sram_256x42_m8`
  - L1I data: 16 × `ics55_ecos_sram_256x42_m8` (8 banks, 2 macros per bank)
  - L1D data: `ics55_ecos_sram_4096x32_m16_ww`
- Setup timing is met at 250 MHz; the synthesis flow does not perform
  physical hold fixing, and the OpenSTA hold report still shows SRAM write-data
  hold violations for ideal-clock synthesis analysis.
- ASIC SRAM mode uses TAGE depth 512 and a 256-entry BTB, with CoreMark10 IPC
  measured at 1.3928 in `UseSram=true` simulation.
- SRAM mode is enabled when `!Sim && !Fpga`; `config/asic.toml` uses it by default.
