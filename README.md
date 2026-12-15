hamshot
=======================

Hamshot is a 2-issue out-of-order RISC-V processor. The current tree contains
the P1 single-issue core (RV32IMC with Zicsr, traps and machine interrupts),
its Verilator/Spike simulation environment and a minimal software platform.

Initialize the Spike submodule before building the simulator:

```sh
git submodule update --init sim/lib/spike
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

This template originates from the [Official Template by Chips Alliance](https://github.com/chipsalliance/chisel-template.git), with multiple changes for better quality of life

- Fit into [Gitea's Template Syntax](https://docs.gitea.com/usage/repository/template-repositories)
- Remove sbt build scripts
