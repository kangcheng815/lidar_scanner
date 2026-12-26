# Vivado batch. Pass "ip" for generation only or "bit" for implementation,
# then nothing, "mock", "live" or "fine" (live with 0.25 degree stations, three turns),
# or "color" (fine plus the OV7670 on JA/JB: photos during the scan, coloured points).
set root [file normalize [file dirname [info script]]/..]
set mock [expr {[lindex $argv 1] eq "mock"}]
set color [expr {[lindex $argv 1] eq "color"}]
set fine [expr {$color || [lindex $argv 1] eq "fine"}]
set live [expr {$fine || [lindex $argv 1] eq "live"}]
set out [expr {$mock ? "$root/build/out_mock/vga" : "$root/build/out_scan"}]
if {$live} {set out $root/build/out_live/[expr {$color ? "color" : $fine ? "fine" : "viewer"}]}
file mkdir $out
set bitname [expr {$color ? "room_color.bit" : $fine ? "room_quarter_3turns.bit" : $live ? "room_filtered_200.bit" : "top_scan.bit"}]
# A failed build must not leave an older bitstream that looks current.
if {[lindex $argv 0] eq "bit"} {file delete -force $out/$bitname}
create_project -force scanner $out/board -part xc7a100tcsg324-1
set board $::env(XILINX_VIVADO)/data/boards/board_files/nexys-a7-100t/D.0/1.3
if {$mock} {
    set here [pwd]
    cd $out
    puts [exec python -E $root/tools/mock_rom.py]
    cd $here
    set_property verilog_define MOCK_BOARD [current_fileset]
    add_files [list $root/rtl/mock/mock_lidar.sv $out/mock_index.mem $out/mock_bytes.mem]
}
if {$live} {
    set_property verilog_define [expr {$color ? "LIVE_BOARD FINE_SCAN COLOR_SCAN" : $fine ? "LIVE_BOARD FINE_SCAN" : "LIVE_BOARD"}] [current_fileset]
    add_files [list $root/data/live.mem $root/data/live_fine.mem $root/data/sin1024.mem \
                    $root/data/ld14p_shift.mem $root/data/sin8192.mem]
    add_files [list $root/rtl/bin2bcd16.v $root/rtl/seg7_driver.v]
    add_files -fileset constrs_1 [list $root/constr/live_keyboard.xdc $root/constr/live_display.xdc]
}
if {$color} {
    add_files [list $root/rtl/camera/photo_store.sv $root/rtl/camera/ov7670_init.sv                     $root/rtl/camera/sccb_master.sv $root/rtl/camera/dvp_rx.sv]
    add_files -fileset constrs_1 $root/constr/nexys_a7_color.xdc
}
if {$mock || $live} {
    add_files [list $root/rtl/mock/scene_vga.sv $root/rtl/mock/lidar_monitor.sv $root/data/splat_span.mem \
                    $root/rtl/ram_qvga.v $root/rtl/game_render.v]
    add_files -fileset constrs_1 $root/constr/mock_vga.xdc
}
create_ip -name mig_7series -vendor xilinx.com -module_name scan_ddr
set_property CONFIG.XML_INPUT_FILE [file normalize $board/mig.prj] [get_ips scan_ddr]
set_property generate_synth_checkpoint false [get_files scan_ddr.xci]
generate_target all [get_ips scan_ddr]
if {[lindex $argv 0] eq "ip"} {exit}
add_files [glob $root/rtl/scan/*.sv]
add_files [list $root/rtl/uart_rx.v $root/rtl/ld14p_parser.v $root/rtl/stepper_ctrl.v $root/data/scan.mem]
add_files -fileset constrs_1 $root/constr/nexys_a7_scan.xdc
set_property top top_scan [current_fileset]
set flags {}
if {$mock} {set flags {-verilog_define MOCK_BOARD}}
if {$live} {set flags {-verilog_define LIVE_BOARD}}
if {$fine} {lappend flags -verilog_define FINE_SCAN}
if {$color} {lappend flags -verilog_define COLOR_SCAN}
synth_design -top top_scan -part xc7a100tcsg324-1 {*}$flags
set_property IOSTANDARD LVCMOS33 [get_ports CLK100MHZ]
write_checkpoint -force $out/scan_synth.dcp
report_utilization -file $out/util.rpt
if {[lindex $argv 0] eq "bit"} {
    if {$live} {read_xdc $root/constr/live_video.xdc}
    opt_design
    place_design
    route_design
    report_timing_summary -file $out/timing.rpt
    if {$live} {
        foreach kind {max min} {
            if {[llength [get_timing_paths -delay_type $kind -slack_lesser_than 0 -max_paths 1 -quiet]]} {
                error "Live timing failed ($kind); see $out/timing.rpt"
            }
        }
    }
    write_bitstream -force $out/$bitname
}
