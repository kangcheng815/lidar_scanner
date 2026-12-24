# Loads the OV7670 bring-up onto a Nexys A7-100T over JTAG (USB on the PROG/UART port, J6).
#   cd build ; vivado -mode batch -source program_camera.tcl
# Build first: vivado -mode batch -source build_camera.tcl -tclargs bit
set root [file normalize [file dirname [info script]]/..]
set bit  $root/build/out_camera/top_camera.bit
if {![file exists $bit]} { error "no $bit - run build_camera.tcl -tclargs bit first" }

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
puts "top_camera loaded over JTAG"
close_hw_target
disconnect_hw_server
