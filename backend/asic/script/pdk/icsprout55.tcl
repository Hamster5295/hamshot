set VTS [list L]

# Respect PDK_DIR (from syn.tcl argv or the sta.tcl environment) and fall back
# to the conventional install location when it is not set.
if {[info exists PDK_DIR] && $PDK_DIR ne ""} {
  set FOUNDARY_PATH $PDK_DIR
} else {
  set FOUNDARY_PATH "/opt/pdk/icsprout55"
}

# ICS55 v2 (9T standard cells) and the original v1 (7T) PDK use different
# directory and cell naming. Detect the installed revision from VERSION.
set PDK_VERSION ""
if {[file exists "$FOUNDARY_PATH/VERSION"]} {
  set fh [open "$FOUNDARY_PATH/VERSION" r]
  set PDK_VERSION [string trim [read $fh]]
  close $fh
}

if {$PDK_VERSION eq "ics55-v2"} {
  set STDCELL_PATH "$FOUNDARY_PATH/IP/STD_cell/ICsprout55_SC9T_BASIC_LVT"
  set LIB_FILE     "$STDCELL_PATH/liberty/ICsprout55_9TLVT_tt_v1p2_25c_basic_nldm.lib"
  set LIB_FILES    [list $LIB_FILE]
  set STDCELL_LEF_FILES [list "$STDCELL_PATH/lef/ICsprout55_9TLVT_basic.lef"]
  set TECH_LEF_FILE "$FOUNDARY_PATH/prtech/techLEF/N551P6M_ecos.lef"
  set TIEHI_CELL_AND_PORT "TIEHIX1_9TLVT Y"
  set TIELO_CELL_AND_PORT "TIELOX1_9TLVT Y"
  set BUF_CELL            "BUFX0P5_9TLVT"
  set DONT_USE_CELLS [list "LAT*" "GLAT*"]
} else {
  set STDCELL_PATH  "$FOUNDARY_PATH/IP/STD_cell/ics55_LLSC_H7C_V1p10C100"
  proc get_lib_path {VT} {
    global STDCELL_PATH
    return "$STDCELL_PATH/ics55_LLSC_H7C${VT}/liberty/ics55_LLSC_H7C${VT}_typ_tt_1p2_25_nldm.lib"
  }
  proc get_stdcell_lef_path {VT} {
    global STDCELL_PATH
    return "$STDCELL_PATH/ics55_LLSC_H7C${VT}/lef/ics55_LLSC_H7C${VT}_ieda.lef"
  }
  set LIB_FILES           [lmap v $VTS {get_lib_path $v}]
  set STDCELL_LEF_FILES   [lmap v $VTS {get_stdcell_lef_path $v}]
  set TECH_LEF_FILE       "$FOUNDARY_PATH/prtech/techLEF/N551P6M_ieda.lef"
  set _VT [lindex $VTS 0]
  set TIEHI_CELL_AND_PORT "TIEHIH7${_VT} Z"
  set TIELO_CELL_AND_PORT "TIELOH7${_VT} Z"
  set BUF_CELL            "BUFX0P5H7${_VT}"
  set DONT_USE_CELLS [list "LAT*"]
}

# Local ICS55 SRAM macro packages and firtool memory adapters.
set SRAM_PDK_DIR  "$PROJ_HOME/pdk/ics55_ecos_sram"
set SRAM_ADAPTERS "$SRAM_PDK_DIR/ics55_ecos_sram_adapters.sv"
set SRAM_VERILOG_STUBS [list \
  "$SRAM_PDK_DIR/ics55_ecos_sram_256x42_m8/verilog/ics55_ecos_sram_256x42_m8_stub.v" \
  "$SRAM_PDK_DIR/ics55_ecos_sram_2048x64_m8_ww/verilog/ics55_ecos_sram_2048x64_m8_ww_stub.v" \
  "$SRAM_PDK_DIR/ics55_ecos_sram_4096x32_m16_ww/verilog/ics55_ecos_sram_4096x32_m16_ww_stub.v"]
set SRAM_LIB_FILES [list \
  "$SRAM_PDK_DIR/ics55_ecos_sram_256x42_m8/lib/ics55_ecos_sram_256x42_m8_tt1p2v25cctyp.lib" \
  "$SRAM_PDK_DIR/ics55_ecos_sram_2048x64_m8_ww/lib/ics55_ecos_sram_2048x64_m8_ww_tt1p2v25cctyp.lib" \
  "$SRAM_PDK_DIR/ics55_ecos_sram_4096x32_m16_ww/lib/ics55_ecos_sram_4096x32_m16_ww_tt1p2v25cctyp.lib"]
