# OoO V2 progress

Updated at `7fd174f` on `v2/OoO` (baseline `ece6345`).

## Implemented

- 16-entry ROB with even/odd banked payload/mapping tables; no operand values or reset on payload arrays.
- Unified integer/FP physical rename namespace (48 ASIC / 64 FPGA / 96 with F), two-wide rename, reverse undo two records/cycle, old-mapping retirement, reclaim mask clears IQ busy bits.
- Independent 4-entry SQ allocated at dispatch; byte-accurate forwarding; precise head store response.
- Issue queue stores only physical tags and control classes; oldest matrix, fixed-latency RR wakeup, WB wakeup for loads/slow ops, raw LSU response wake for loads, physical tags carried in completion bypass.
- Registered PRF read stage then combinational execute then registered 2-slot WB plus registered LSU response port. Three-write PRF (3 distributed RAM banks + 2-bit LVT on FPGA, one array for ASIC). No PRF deferred collision stall.
- Branch redirect preserves older IQ/RR/ROB/LQ entries, filters younger LQ suffix by truncation, cancels unaccepted loads and drains accepted killed loads. Branch and memory never pair.
- Parameterized TAGE depth; sim configs use 512, FPGA 512, ASIC 128. `Fpga` selects PRF storage and physical register count.
- New directed apps `sim/app/ooo` and `sim/app/ooo-f` for rollback/partial stores/f0 hazards.

## Verification

- IMC regression: 85/85 pass (`/tmp/opencode/ooo-v2-tests/run.sh sim/build/emu imc`).
- IMCF regression: 253/253 pass (same script `f`).
- CoreMark 2iter -O2 sim config: 467,495 timed ticks, full 489,460 cycles, IPC 1.2225, branch miss 3605/127590. Baseline ece6345: 439,463 timed ticks, IPC ~1.31. Deficit is mostly extra pipeline load latency/branch resolution.

## PPA snapshots

- Baseline ece6345 Artix-7 xc7a200t: 27,067 LUT (25,367 logic + 1,700 LUTRAM), 7,216 FF, WNS -13.538ns @100MHz, 0.340W estimate.
- Baseline ASIC (icsprout55 TT, 300MHz): area 285,571, worst slack -2.514ns.
- Current snapshot (before LQ truncation / cleanup) exported to `/tmp/opencode/ooo-ppa3/{fpga,asic}`; synth jobs launched 2026-12-17 ~01:39. Reports under those dirs when complete.
- Earlier 2-stage WB checkpoint `/tmp/opencode/ooo-ppa2` reached 12.3k synth LUT and -8.4ns, but 3W PRF and pipeline changes since then need fresh reports.
