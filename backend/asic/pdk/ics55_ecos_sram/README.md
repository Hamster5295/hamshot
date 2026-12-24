# ICS55 ECOS SRAM macros

Generated with the ECOS Factory SRAM compiler:
<https://factory.openecos.com/ip/sram>

Packages are pinned from the `openecos-projects/ics55_ecos_sram` GitHub
releases:

| Macro | Configuration | Release |
|---|---|---|
| `ics55_ecos_sram_2048x64_m8_ww` | words=2048, bits=64, mux=8, vt=0, wordWrite=1, busFormat=1, ringless | `sram-v1-a11f8c078839d8d86c8a2887bc66b1b60f9b8544a835fe3b2cd160958cf762b5` |
| `ics55_ecos_sram_4096x32_m16_ww` | words=4096, bits=32, mux=16, vt=0, wordWrite=1, busFormat=1, ringless | `sram-v1-e9b5aa261c511f10cf62339bdaf8284f48d0f5030c4e92ae3976cd253b8a7438` |

`ics55_ecos_sram_adapters.sv` maps the external memory interfaces emitted by
`firtool --repl-seq-mem` (`mem_ext`, `mem_0_ext`) onto these single-port
macros.
