# Volatile JTAG only. No argument lists devices; "load" programs the live build.
set root [file normalize [file dirname [info script]]/..]
set bit $root/build/out_live/viewer/room_filtered_200.bit
if {$argv ni {{} load}} {error "Expected no arguments or -tclargs load"}
set load [expr {$argv eq "load"}]
if {$load && ![file isfile $bit]} {error "Build first with build/build_scan.tcl -tclargs bit live"}
open_hw_manager
connect_hw_server
set targets [get_hw_targets -quiet]
puts "JTAG targets: $targets"
if {[llength $targets] == 1} {
    open_hw_target [lindex $targets 0]
    set devices [get_hw_devices -quiet xc7a100t*]
    puts "Artix-7 100T devices: $devices"
    if {$load} {
        if {[llength $devices] != 1} {error "Expected exactly one xc7a100t"}
        set device [lindex $devices 0]
        set_property PROGRAM.FILE $bit $device
        program_hw_devices $device
        puts "Loaded filtered keyboard room viewer, double-tabs-up one-way 200 degree JD1 scanner. Check cable clearance, LED14 and LED7 before pressing BTNC."
    }
    close_hw_target
} elseif {$load} {
    error "Expected exactly one JTAG target. Check J6 and board power."
}
disconnect_hw_server
close_hw_manager
