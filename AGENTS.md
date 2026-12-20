# Hamshot

Hamshot aims to implement a RV32IMAF[D][C] processor for edge calculations.

Hamshot is implemented in Chisel.


## Goal

1. Benchmark against ARM Cortex-M7 in performance and area
2. Parameterize through Chisel's high-level language features
3. Comprehensive design, simulation and backend analysis


## Arch

Hamshot reuests the following architectures:

1. RV32IMAF with configurable D and C
2. M, S and U privilege modes
3. Traps and interrupts
4. PMP, PMA and SV39
5. L1 & L2 Cache
6. Configurable Bus (AXI, wishbone, etc.)

Microarch features:

1. **2-way** decode & issue
2. Superscalar by scoreboard & ROB
3. Dynamic branch prediction (Gshare or else)


## Style & Conversions

### Formatting

Scalafmt should be used for code formats. **Every code change** should be formatted by `./mill _.reformat`. 

Formatting is checked at git commits.


### Chisel

Multiple styles apply to Chisel implemention.

1. Naming: always follow the PascalCase, even with Acronyms and Initialisms. (Sram, Btb, etc.)
2. Memory: always use Chisel's SyncReadMem and other memory APIs
3. Module: always explicitly define IO class for major modules, e.g. `class XxxIO extends Bundle` for `class Xxx extends Module`, and io should be declared on first line of module
4. Parameters: for single core (CPU + L1 Cache), use implicit p: HamshotParameter for parameterization
5. Interface: use Valid/Decoupled instead of manually adding valid/ready signals
6. DSP: harith lib provides a set of verified DSP modules with PPA info, see https://codeberg.org/hamster5295/harith
7. Comments: add port/signal contracts in major modules (e.g. the delay cycle, whether valid is comb logic related to ready, etc. )
8. FSM states: name state constants `sXxx` (e.g. `sIdle`, `sBusy`); when a module has multiple FSMs, include the domain after `s` (e.g. `sMduIdle`).
9. Selectors: use `Mux` / `MuxLookup` / `MuxCase` for simple combinational selection; keep `when` for sequential updates, side effects, handshakes and memory writes.


### Git

Always commit after code changes, unless user request not to do so.

Do **atomic** commits, one feature at a time.

Use *Conventional Commits* for commit messages, i.e. `feat: xxx`, `fix: xxx`, `refactor: xxx`.


### Docs

2 types of docs exists:

1. Docs for agents only, used to save context/progress. These docs should be placed in `./.agent/` dir. **Record the git hash where it's updated below headlines** to track whether information is up to date, and should be removed whenever they're no longer used.
2. Docs for public, used to introduce the project. These docs should be placed in `./docs` dir.
