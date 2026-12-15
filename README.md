hamshot
=======================

Hamshot is a 2-issue out-of-order RISC-V processor. The current tree contains
the P1 single-issue core (RV32IMC with Zicsr, traps and machine interrupts),
its Verilator/Spike simulation environment and a minimal software platform.

Initialize the required submodules before building:

```sh
git submodule update --init sim/lib/spike sim/app/riscv-arch-test
```

## Quick start

Build the Verilator model, compile the dummy program and run it:

```sh
make sim APP=dummy
```

Generate an FST waveform at `sim/build/wave.fst`:

```sh
make wave APP=dummy
```

Export SystemVerilog to `sim/rtl` and run a generic Yosys synthesis:

```sh
make verilog
make synth
```

The P1 core is a sequential single-issue implementation. Simulation steps
Spike on every retired instruction or trap and compares PC, integer registers
and machine CSRs. Programs live under `sim/app`; `common` provides startup,
stack setup and the simulator result write, while `dummy` is the first
executable.

Architectural tests use `riscv-arch-test` (ACT4). The generated self-checking
ELFs cover RV32I, M, Zca/C, Zicsr and Zifencei. The flow needs `uv` and Sail
0.17.1; point `SAIL_RISCV_SIM` at the Sail simulator or put
`sail_riscv_sim` on `PATH`.

```sh
# Run the full generated suite with Spike difftest enabled
make arch-test

# Build and run one complete self-checking program through the normal flow
make sim APP=arch-test

# Optional overrides
make sim APP=arch-test ACT_TEST=rv32i/I/I-add-00
make -C sim/app/arch-test run-all SAIL_RISCV_SIM=/path/to/sail_riscv_sim
```

This template originates from the [Official Template by Chips Alliance](https://github.com/chipsalliance/chisel-template.git), with multiple changes for better quality of life

- Fit into [Gitea's Template Syntax](https://docs.gitea.com/usage/repository/template-repositories)
- Remove sbt build scripts
