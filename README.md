hamshot
=======================

Hamshot is a 2-issue out-of-order RISC-V processor. The current tree contains
the dual-issue, out-of-order-issue, in-order-commit core with a 16-entry ROB
(RV32IMC with Zicsr, traps and machine interrupts), its Verilator/Spike
simulation environment and a minimal software platform.

Initialize the required submodules before building:

```sh
git submodule update --init sim/lib/spike sim/lib/mini-gdbstub sim/app/arch-test/repo sim/app/arch-test/sail
```

## Quick start

Build the Verilator model, compile the dummy program and run it:

```sh
make sim APP=dummy

# Disable Spike difftest (enabled by default)
make sim APP=dummy DIFF=0

# Print detailed pipeline performance counters
make sim APP=dummy STATS=1

# Function-call-heavy benchmark for branch prediction evaluation
make sim APP=call-bench STATS=1
```

Generate an FST waveform at `sim/app/build/dummy/dummy.fst`:

```sh
make wave APP=dummy
```

Debug with GDB over the built-in stub (`127.0.0.1:5555`):

```sh
# Terminal 1
make gdb-server

# Terminal 2
make gdb APP=dummy
```

Export SystemVerilog to `sim/rtl` and run a generic Yosys synthesis. Export
configuration is selected with a TOML file; `config/sim.toml` enables
simulation ports (`Sim = true`) and `config/synth.toml` disables them:

```sh
make verilog
make synth

# Direct export
./mill hamshot.runMain hamshot.Cli --target-dir sim/rtl --config config/sim.toml
```

The core issues up to two instructions per cycle out of order from a 16-entry
ROB and retires up to two instructions per cycle in program order. Simulation
steps Spike for each retired instruction or trap and compares PC, integer
registers and machine CSRs. Programs live under `sim/app`; `common`
provides startup, stack setup and the simulator result write, while `dummy` is
the first executable.

Architectural tests use `riscv-arch-test` (ACT4). The generated self-checking
ELFs cover RV32I, M, Zca/C, Zicsr and Zifencei. The flow needs `uv` and builds
Sail 0.17.1 from the `sim/app/arch-test/sail` submodule into
`sim/app/arch-test/build/arch-test/sail` on first use. Building Sail requires a
system Sail compiler (>= 0.20.3, e.g. from `opam install sail`), CMake, a C++
compiler and `libgmp-dev`. Point `SAIL_RISCV_SIM` at an external simulator to
skip that build.

```sh
# Run the full generated suite with Spike difftest enabled
make arch-test

# Build and run one complete self-checking program through the normal flow
make sim APP=arch-test

# Optional overrides
make sim APP=arch-test ACT_TEST=rv32i/I/I-add-00
make -C sim/app/arch-test run-all SAIL_RISCV_SIM=/path/to/sail_riscv_sim

# F extension configuration and ACT suite
make arch-test-f
make sim APP=arch-test SIM_CONFIG=config/sim-f.toml ACT_TEST=rv32i/F/F-fadd.s-00
```

This template originates from the [Official Template by Chips Alliance](https://github.com/chipsalliance/chisel-template.git), with multiple changes for better quality of life

- Fit into [Gitea's Template Syntax](https://docs.gitea.com/usage/repository/template-repositories)
- Remove sbt build scripts
