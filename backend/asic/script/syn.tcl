# Copyright 2020 Efabless Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#===========================================================
#   set parameter
#===========================================================
set DESIGN                  [lindex $argv 0]
set PDK                     [lindex $argv 1]
set PDK_DIR                 [lindex $argv 2]
set VERILOG_FILES           [string map {"\"" ""} [lindex $argv 3]]
set NETLIST_SYN_V           [lindex $argv 4]
set VERILOG_INCLUDE_DIRS    ""
set RESULT_DIR              [file dirname $NETLIST_SYN_V]

source "[file dirname [info script]]/common.tcl"

set CLK_FREQ_MHZ            250
if {[info exists env(CLK_FREQ_MHZ)]} {
  set CLK_FREQ_MHZ          $::env(CLK_FREQ_MHZ)
} else {
  puts "Warning: Environment CLK_FREQ_MHZ is not defined. Use $CLK_FREQ_MHZ MHz by default."
}
set CLK_PERIOD_NS           [expr 1000.0 / $CLK_FREQ_MHZ]
set CLK_PERIOD_PS           [expr 1000.0 * $CLK_PERIOD_NS]
# ABC maps purely combinational cones without physical wire parasitics or
# sequential cell clock-to-Q/setup delays, so over-constrain its delay target
# to leave margin for the final OpenSTA check.
set ABC_PERIOD_PS           [expr {$CLK_PERIOD_PS * 0.875}]

set LIBS [concat {*}[lmap lib $LIB_FILES {concat "-liberty" $lib}]]
set EXCLUDE_CELLS [concat {*}[lmap cell $DONT_USE_CELLS {concat "-dont_use" $cell}]]

#===========================================================
#   set parameter for ABC
#===========================================================

set driver $BUF_CELL
# unit: pF
set cap_load 1.6

# maximum fanout target; expanded into script/abc.script's ${max_FO} placeholder
set max_FO 64

#===========================================================
#   scripts for ABC
#===========================================================

# Create SDC File
set sdc_file $RESULT_DIR/abc.sdc
set outfile [open ${sdc_file} w]
puts $outfile "set_driving_cell ${driver}"
puts $outfile "set_load ${cap_load}"
close $outfile

#===========================================================
#   main running
#===========================================================
yosys -import

# Firtool embeds emitted metadata files as non-Verilog sections at the end of
# the single output file when --repl-seq-mem is active. Strip them into a
# build intermediate before reading the RTL.
set clean_verilog_files [list]
set clean_idx 0
foreach file $VERILOG_FILES {
  set clean_file "$RESULT_DIR/rtl_${clean_idx}.sv"
  incr clean_idx
  set in_fh [open $file r]
  set out_fh [open $clean_file w]
  while {[gets $in_fh line] >= 0} {
    if {[string match "// ----- 8< ----- FILE*" $line]} {
      break
    }
    puts $out_fh $line
  }
  close $in_fh
  close $out_fh
  lappend clean_verilog_files $clean_file
}

# read verilog files
foreach file $clean_verilog_files {
  read_verilog -sv $file
}
foreach file $SRAM_VERILOG_STUBS {
  read_verilog -sv -lib $file
}
read_verilog -sv $SRAM_ADAPTERS

# load liberty file before checking
foreach l $LIB_FILES { read_liberty -lib $l }

# Keep the fetch and predictor boundaries so the late response-derived
# selection logic is not merged into the predictor table cones.
foreach m {FetchUnit BranchPredictor} {
  setattr -mod -set keep_hierarchy 1 $m
}

# generic synthesis (coarse)
synth -top $DESIGN -flatten -run :fine

# share -aggressive
onehot
muxpack
opt_demorgan
opt_ffinv

# generic synthesis (fine). The internal generic abc pass is skipped because
# the technology mapping below runs abc with the target liberty file, which
# makes the generic LUT mapping a redundant (and slow) extra layer.
synth -noabc -run fine:

# remove unused cells and wires
opt_clean -purge

# split internal nets
splitnets -format __v
# rename DFFs from the driven signal
yosys rename -wire -suffix _reg_p t:*DFF*_P*
yosys rename -wire -suffix _reg_n t:*DFF*_N*
# rename all other cells
autoname t:*DFF* %n

# technology mapping for clockgate
clockgate {*}$LIBS {*}$EXCLUDE_CELLS

# technology mapping for flip-flops
dfflibmap {*}$LIBS {*}$EXCLUDE_CELLS

# optimize the design
opt -undriven -purge

# technology mapping for cells.
# The ABC script lives in script/abc.script. yosys only emits `source <file>`
# for a file script (it does NOT expand placeholders), so {D} and ${max_FO}
# are expanded here before the generated script is handed to abc.
set abc_tmpl [open "$PROJ_HOME/script/abc.script" r]
set abc_text [read $abc_tmpl]
close $abc_tmpl
set abc_text [string map [list "\${max_FO}" $max_FO "{D}" "-D $ABC_PERIOD_PS"] $abc_text]
set abc_script_file $RESULT_DIR/abc.script
set abc_fh [open $abc_script_file w]
puts $abc_fh $abc_text
close $abc_fh

log "\[INFO\]: USING ABC SCRIPT $PROJ_HOME/script/abc.script"

abc -constr "$sdc_file" \
  {*}$LIBS {*}$EXCLUDE_CELLS \
  -script "$abc_script_file" \
  -showtmp

# technology mapping for constant hi- and/or lo-drivers
hilomap -singleton -hicell {*}$TIEHI_CELL_AND_PORT -locell {*}$TIELO_CELL_AND_PORT

# replace undef values with defined constants
setundef -zero

# remove unused cells and wires
opt_clean -purge

# Generate public names for the various nets, resulting in very long names that include
# the full heirarchy, which is preferable to the internal names that are simply
# sequential numbers such as `_000019_`. Renamed net names can be very long, such as:
#     manual_reset_gf180mcu_fd_sc_mcu7t5v0__dffq_1_Q_D_gf180mcu_ \
#     fd_sc_mcu7t5v0__nor3_1_ZN_A1_gf180mcu_fd_sc_mcu7t5v0__aoi21_ \
#     1_A2_A1_gf180mcu_fd_sc_mcu7t5v0__nand3_1_ZN_A3_gf180mcu_fd_ \
#     sc_mcu7t5v0__and3_1_A3_Z_gf180mcu_fd_sc_mcu7t5v0__buf_1_I_Z
autoname

# write synthesized design for netlist simulation without splitting module ports
write_verilog -noattr -noexpr -nohex -nodec -defparam $NETLIST_SYN_V.sim

# splitting nets resolves unwanted compound assign statements in netlist (assign {..} = {..}
splitnets -format __v -ports

# remove unused cells and wires
opt_clean -purge

# load liberty file before checking
foreach l $LIB_FILES { read_liberty -lib $l }

# reports
tee -o $RESULT_DIR/synth_check.txt check -mapped
tee -o $RESULT_DIR/synth_stat.txt stat {*}$LIBS

# write synthesized design
write_verilog -noattr -noexpr -nohex -nodec -defparam $NETLIST_SYN_V
