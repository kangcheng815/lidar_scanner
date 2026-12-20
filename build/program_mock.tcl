# Default is discovery only. Pass -tclargs load for volatile JTAG programming.
set root [file normalize [file dirname [info script]]/..]
set bit $root/build/out_mock/vga/top_scan.bit
set load [expr {$argv eq "load"}]
if {$load && ![file isfile $bit]} {error "Build the VGA mock bitstream first"}
open_hw_manager
connect_hw_server
set targets [get_hw_targets -quiet]
puts "JTAG targets: $targets"
if {[llength $targets] == 1} {
    open_hw_target [lindex $targets 0]
    set devices [get_hw_devices -quiet xc7a100t*]
    puts "Artix-7 100T devices: $devices"
    if {$load} {
        if {[llength $devices] != 1} {error "Expected one xc7a100t"}
        set device [lindex $devices 0]
        set_property PROGRAM.FILE $bit $device
        program_hw_devices $device
        puts "Loaded VGA mock via JTAG. Wait for LED14, then press BTNC."
    }
    close_hw_target
} elseif {$load} {
    error "Expected exactly one JTAG target. Check J6 and board power."
}
disconnect_hw_server
close_hw_manager
