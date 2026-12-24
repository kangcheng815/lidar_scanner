# Loads the UART line diagnostic onto a Nexys A7-100T connected by USB (the PROG/UART port, J6), over JTAG.
# The design is lost when the board is powered off; that is fine for a bring-up test.
#   cd build ; vivado -mode batch -source program_diag.tcl
# Build first: vivado -mode batch -source build_diag.tcl -tclargs bit
set root [file normalize [file dirname [info script]]/..]
set bit  $root/build/out_diag/top_diag.bit
if {![file exists $bit]} { error "no $bit - run build_diag.tcl -tclargs bit first" }

open_hw_manager
connect_hw_server -allow_non_jtag
set targets [get_hw_targets -quiet]
if {[llength $targets] == 0} {
    error "no board found: check the USB cable on the PROG/UART port and that the power switch is on"
}
open_hw_target [lindex $targets 0]
set dev [lindex [get_hw_devices xc7a100t_0] 0]
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
puts "the UART line diagnostic loaded over JTAG"
close_hw_target
disconnect_hw_server
