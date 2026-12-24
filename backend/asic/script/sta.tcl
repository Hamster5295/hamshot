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
#
#   Run with:
#     TOP=<module> PDK=<pdk> PDK_DIR=<pdk dir> \
#     NETLIST=<netlist.v> REPORT_DIR=<report dir> \
#     sta -no_init -no_splash -exit script/sta.tcl
#
#   Every parameter falls back to a sensible default, so the script
#   can also be run straight from the asic directory.
#===========================================================
proc env_or {name default} {
  global env
  if {[info exists env($name)] && $env($name) ne ""} {
    return $env($name)
  }
  return $default
}

set DESIGN     [env_or TOP Hamshot]
set PDK        [env_or PDK icsprout55]
set PDK_DIR    [env_or PDK_DIR /opt/pdk/icsprout55]
set PROJ_HOME  [env_or PROJ_HOME [pwd]]
set NETLIST    [env_or NETLIST $PROJ_HOME/build/syn/$DESIGN.netlist.v]
set RESULT_DIR [env_or REPORT_DIR $PROJ_HOME/report]

if {![file exists $NETLIST]} {
  puts "Error: netlist '$NETLIST' does not exist. Run 'make syn' first."
  exit 1
}
file mkdir $RESULT_DIR

# PDK definitions (LIB_FILES, BUF_CELL, ...)
source $PROJ_HOME/script/pdk/$PDK.tcl

#===========================================================
#   read design
#===========================================================
foreach lib $LIB_FILES { read_liberty $lib }
foreach lib $SRAM_LIB_FILES { read_liberty $lib }
read_verilog $NETLIST
link_design $DESIGN

#===========================================================
#   constraints
#
#   default.sdc creates the core clock and defines clk_io_pct.
#===========================================================
source $PROJ_HOME/script/default.sdc

set CLK_PERIOD_NS [expr {1000.0 / $CLK_FREQ_MHZ}]
set io_delay     [expr {$CLK_PERIOD_NS * $clk_io_pct}]

set clk_port [get_ports $CLK_PORT_NAME]
set data_inputs [list]
foreach port [all_inputs] {
  if {![string equal $port $clk_port]} {
    lappend data_inputs $port
  }
}
set data_outputs [all_outputs]

# Raw (non-registered) outputs and register data pins, used for the three
# interface/critical-path reports below.
set raw_outputs [list]
foreach port [all_outputs] {
  if {![string match "*_reg*" [get_full_name $port]]} {
    lappend raw_outputs $port
  }
}
set reg_data_pins [all_registers -data_pins]

set driver   [env_or DRIVER_CELL $BUF_CELL]
set cap_load [env_or CAP_LOAD 0.05]

if {[llength $data_inputs] > 0} {
  set_driving_cell -lib_cell $driver $data_inputs
  set_input_delay -clock core_clock $io_delay $data_inputs
}
if {[llength $data_outputs] > 0} {
  set_load $cap_load $data_outputs
  set_output_delay -clock core_clock $io_delay $data_outputs
}

#===========================================================
#   reports
#===========================================================
report_checks -path_delay max -format full_clock_expanded -digits 4 > $RESULT_DIR/timing.rpt
report_checks -path_delay min -format full_clock_expanded -digits 4 > $RESULT_DIR/timing.hold.rpt
report_checks -path_delay max -format summary -group_count 20 -endpoint_count 1 -digits 4 > $RESULT_DIR/timing.summary.rpt

# Three delay views:
#   in  - worst max path starting at a data input (input-side logic delay)
#   out - worst max path ending at a raw output (output-side logic delay)
#   max - worst max path ending at a register (true register-to-register Fmax)
if {[llength $data_inputs] > 0} {
  report_checks -path_delay max -from $data_inputs -format full_clock_expanded -digits 4 > $RESULT_DIR/timing.in.rpt
}
if {[llength $raw_outputs] > 0} {
  report_checks -path_delay max -to $raw_outputs -format full_clock_expanded -digits 4 > $RESULT_DIR/timing.out.rpt
}
if {[llength $reg_data_pins] > 0} {
  report_checks -path_delay max -to $reg_data_pins -format full_clock_expanded -digits 4 > $RESULT_DIR/timing.max.rpt
}

# OpenSTA 2.0.17's aggregate report_power can abort on a NaN cell power.
# Fall back to summing the per-instance report so the flow still emits a
# usable power summary.
proc sum_power_report {path} {
  set internal 0.0
  set switching 0.0
  set leakage 0.0
  set total 0.0
  set count 0
  set fh [open $path r]
  while {[gets $fh line] >= 0} {
    set fields [regexp -all -inline {\S+} $line]
    if {[llength $fields] < 5} {
      continue
    }
    set ok 1
    foreach field [lrange $fields 0 3] {
      if {![regexp {^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$} $field]} {
        set ok 0
        break
      }
    }
    if {!$ok} {
      continue
    }
    set internal  [expr {$internal + [lindex $fields 0]}]
    set switching [expr {$switching + [lindex $fields 1]}]
    set leakage   [expr {$leakage + [lindex $fields 2]}]
    set total     [expr {$total + [lindex $fields 3]}]
    incr count
  }
  close $fh
  return [list $count $internal $switching $leakage $total]
}

set pwr_tmp "$RESULT_DIR/power.instances.tmp"
set pwr_complete 1
if {[catch {report_power -instances [get_cells *] -digits 4 > $pwr_tmp} pwr_err]} {
  set pwr_complete 0
  puts "Warning: OpenSTA per-instance power report stopped early: $pwr_err"
}
lassign [sum_power_report $pwr_tmp] pwr_count pwr_int pwr_sw pwr_leak pwr_total
file delete -force $pwr_tmp

set reg_tmp "$RESULT_DIR/power.registers.tmp"
set reg_complete 1
if {[catch {report_power -instances [all_registers] -digits 4 > $reg_tmp} reg_err]} {
  set reg_complete 0
  puts "Warning: OpenSTA register power report stopped early: $reg_err"
}
lassign [sum_power_report $reg_tmp] reg_count reg_int reg_sw reg_leak reg_total
file delete -force $reg_tmp
set comb_int  [expr {$pwr_int - $reg_int}]
set comb_sw   [expr {$pwr_sw - $reg_sw}]
set comb_leak [expr {$pwr_leak - $reg_leak}]
set comb_total [expr {$pwr_total - $reg_total}]

set pwr_fh [open $RESULT_DIR/power.rpt w]
puts $pwr_fh "Group                  Internal  Switching    Leakage      Total"
puts $pwr_fh "                          Power      Power      Power      Power"
puts $pwr_fh "----------------------------------------------------------------"
puts $pwr_fh [format "Sequential         %.4e %.4e %.4e %.4e  (%d cells)" \
  $reg_int $reg_sw $reg_leak $reg_total $reg_count]
puts $pwr_fh [format "Combinational      %.4e %.4e %.4e %.4e  (%d cells)" \
  $comb_int $comb_sw $comb_leak $comb_total [expr {$pwr_count - $reg_count}]]
puts $pwr_fh "----------------------------------------------------------------"
puts $pwr_fh [format "Total              %.4e %.4e %.4e %.4e  (%d cells)" \
  $pwr_int $pwr_sw $pwr_leak $pwr_total $pwr_count]
if {!$pwr_complete || !$reg_complete} {
  puts $pwr_fh ""
  puts $pwr_fh "Note: OpenSTA per-instance report stopped early on a NaN cell power."
  puts $pwr_fh "      Totals sum the reported cells only."
}
close $pwr_fh

set summary [open $RESULT_DIR/sta.rpt w]
puts $summary "OpenSTA summary for $DESIGN"
puts $summary "clock        : $CLK_PORT_NAME = $CLK_FREQ_MHZ MHz (period $CLK_PERIOD_NS ns)"
puts $summary "io delay     : $io_delay ns (${clk_io_pct} of the period)"
puts $summary "driver/load  : $driver / $cap_load pF"
puts $summary ""
close $summary
report_worst_slack -digits 4 >> $RESULT_DIR/sta.rpt
report_tns -digits 4 >> $RESULT_DIR/sta.rpt
report_wns -digits 4 >> $RESULT_DIR/sta.rpt
report_clock_properties >> $RESULT_DIR/sta.rpt

set check [open $RESULT_DIR/check.rpt w]
puts $check "check_setup -verbose for $DESIGN"
puts $check ""
close $check
check_setup -verbose >> $RESULT_DIR/check.rpt

puts "STA reports written to $RESULT_DIR"
