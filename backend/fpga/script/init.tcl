create_project -force hamshot . -part xc7a200t
set rtl_file [expr {[info exists ::env(RTL_FILE)] ? $::env(RTL_FILE) : "../rtl/Hamshot.sv"}]
add_files $rtl_file
add_files ../script/constraints.xdc
