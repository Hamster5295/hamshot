# Hamshot

Hamshot is a 2-issue out-of-order RISC-V processor for edge calculations.

The core implements RV32IMAC, Zicsr and Zifencei, with support for M/S/U
privilege modes, traps and interrupts, an Sv32 MMU and configurable L1 caches.
The F extension is optional and can be enabled through the build configuration.


## Architecture

Hamshot uses a dual-issue, out-of-order-issue, in-order-commit pipeline. The
main flow is:

1. 2-wide fetch and decode
2. 2-wide rename and dispatch
3. Out-of-order issue from a 9-entry issue queue
4. Dual execution
5. In-order commit of up to two instructions per cycle from a 32-entry ROB

The top-level `HamshotCore` is wiring-only and instantiates the functional
submodules: `Frontend`, `Rob`, `Exu`, `DataAccessUnit`, `Mmu`, `SystemControl`,
`CompletionUnit`, `CommitUnit`, `RedirectUnit` and `SimMonitor`.


### Frontend

- The fetch unit uses a 64-bit fetch port with up to four outstanding requests
  and a halfword ring buffer. Two variable-length instructions can be expanded
  and dispatched per cycle.
- Branch prediction uses a two-level TAGE predictor with a bimodal base table,
  two tagged tables with 24/32-bit histories, a 256-entry indirect target BTB,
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
  caches. The L1D is write-back/write-allocate by default. Cache tag, valid and
  dirty states are stored in distributed RAM; the data arrays use synchronous
  memory.
- The dual-core configuration (`HamshotDual`) connects private coherent L1
  caches to a shared 32 KB, 4-way, 32-byte-line L2 cache. In this configuration
  the L1D switches to write-through/no-write-allocate and the L2 maintains the
  coherence directory and issues snoop invalidations.
- The BIU supports a normalized simple bus interface and an AXI4 master
  interface, selected by `HamshotParameter.BiuKind`.


### System Control

- `SystemControl` contains the `CsrFile` and handles CSR operations, trap and
  interrupt delegation, `mret`/`sret`, `sfence.vma`, `fence`/`fence.i`, `satp`
  updates and the cache-maintenance handshake.
- `RedirectUnit` registers branch, trap, `mret`/`sret` and pipeline-flush
  redirects and prepares BPU recovery state.
- `SimMonitor` generates the simulation commit trace, architectural state and
  performance statistics when `HamshotParameter.Sim` is enabled.


## PPA

### CoreMark

Measured with `sim/app/coremark` using the default simulation configuration
(`config/sim.toml`, TAGE depth 1024), GCC 15.2.0 with `-O2`, 5000 iterations,
a 100 MHz clock definition, and `PERFORMANCE_RUN=1`. The timed region runs for
11.07 s at 100 MHz and validates (`Correct operation validated`).

**Default**

- Perf       = 4.515 CoreMark/MHz
- IPC        = 1.3012 (full program: 1,441,042,174 instructions / 1,107,431,360 cycles)
- BranchMiss = 2.13% (6,522,557 / 305,648,371)
- L1 cache hit rate = 99.99997% (1,308,240,352 / 1,308,240,765)
- Total ticks = 1,107,403,910 (5000 iterations)


### FPGA

Characteristics were estimated using Xilinx Artix-7 `xc7a200t` with
`config/fpga.toml` and a 100 MHz timing constraint.

**Default**

- Power = 359 mW
- Clock Freq = 100 MHz (timing met, WNS = +0.151 ns, WHS = +0.057 ns)
- Utilization
  - LUT as Logic = 20,728
  - LUT as Memory = 4,606
  - FF  = 9,130
  - BRAM = 8
  - DSP = 4


### ASIC

An ASIC synthesis/STA flow is available under `backend/asic`, but results for
the current revision are not included here.
