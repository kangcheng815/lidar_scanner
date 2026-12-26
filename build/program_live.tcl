# Volatile JTAG only. No argument lists devices; "load" programs the live build,
# "load fine" the slow one (0.25 degree stations, three LiDAR turns each).
set root [file normalize [file dirname [info script]]/..]
set fine [expr {$argv eq "load fine"}]
set bit $root/build/out_live/[expr {$fine ? "fine/room_quarter_3turns.bit" : "viewer/room_filtered_200.bit"}]
if {$argv ni {{} load {load fine}}} {error "Expected no arguments, -tclargs load or -tclargs load fine"}
set load [expr {$argv ne ""}]
if {$load && ![file isfile $bit]} {error "Build first with build/build_scan.tcl -tclargs bit [expr {$fine ? {fine} : {live}}]"}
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
        puts "Loaded $bit"
        puts "Loaded filtered keyboard room viewer, double-tabs-up one-way 200 degree JD1 scanner. Every scan: turntable and cables at the start mark, SW1 down then up, check LED14 and LED7, press BTNC."
        puts "Next scan, other place or height (up to [expr {$fine ? 2 : 4}] in all): do not reset or unplug the board. Hold BTND for 1 s to rewind (done when LED6-0 have counted down to all off; check the start mark), move the scanner, arrow roughly parallel to the first, SW1 down then up, press BTNC."
        puts "SW3 up: the next scan replaces the latest one. SW3 down: it is added. LED11-8 = 0101: no ceiling found; 0110: walls do not fit, scan dropped."
        puts "BTND: only while the motor has not slipped and nobody has turned the turntable. Press BTND or BTNC to stop. Never reset before rewinding."
    }
    close_hw_target
} elseif {$load} {
    error "Expected exactly one JTAG target. Check J6 and board power."
}
disconnect_hw_server
close_hw_manager
