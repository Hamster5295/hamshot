# ICS55 ECOS SRAM macros

Generated with the ECOS Factory SRAM compiler:
<https://factory.openecos.com/ip/sram>

Packages are pinned from the `openecos-projects/ics55_ecos_sram` GitHub
releases:

| Macro | Configuration | Release |
|---|---|---|
| `ics55_ecos_sram_256x42_m8` | words=256, bits=42, mux=8, vt=0, wordWrite=0, busFormat=1, ringless | `sram-v1-bf2bcf5a7d09be569459e3ef75e4b8e3043d21e6cfe268a4c83aac3324035f6c` |
| `ics55_ecos_sram_2048x64_m8_ww` | words=2048, bits=64, mux=8, vt=0, wordWrite=1, busFormat=1, ringless | `sram-v1-a11f8c078839d8d86c8a2887bc66b1b60f9b8544a835fe3b2cd160958cf762b5` |
| `ics55_ecos_sram_4096x32_m16_ww` | words=4096, bits=32, mux=16, vt=0, wordWrite=1, busFormat=1, ringless | `sram-v1-e9b5aa261c511f10cf62339bdaf8284f48d0f5030c4e92ae3976cd253b8a7438` |

`ics55_ecos_sram_adapters.sv` maps the external memory interfaces emitted by
`firtool --repl-seq-mem` onto these single-port macros:

- `mem_ext`: packed L1I/L1D tag+valid+dirty (256×42, bit-write mask)
- `mems_0_ext`: banked L1I data array (256×64 per bank, two 256×42 macros)
- `mem_0_ext`: L1D data array (4096×32, word write)
