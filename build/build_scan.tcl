# Vivado batch. Pass "ip" for generation only or "bit" for implementation.
set root [file normalize [file dirname [info script]]/..]
set mock [expr {[lindex $argv 1] eq "mock"}]
set out [expr {$mock ? "$root/build/out_mock/vga" : "$root/build/out_scan"}]
file mkdir $out
create_project -force scanner $out/board -part xc7a100tcsg324-1
set board $::env(XILINX_VIVADO)/data/boards/board_files/nexys-a7-100t/D.0/1.3
if {$mock} {
    set here [pwd]
    cd $out
    puts [exec python -E $root/tools/mock_rom.py]
    cd $here
    set_property verilog_define MOCK_BOARD [current_fileset]
    add_files [glob $root/rtl/mock/*.sv]
    add_files [list $out/mock_index.mem $out/mock_bytes.mem $root/data/splat_span.mem \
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
synth_design -top top_scan -part xc7a100tcsg324-1 {*}$flags
set_property IOSTANDARD LVCMOS33 [get_ports CLK100MHZ]
write_checkpoint -force $out/scan_synth.dcp
report_utilization -file $out/util.rpt
if {[lindex $argv 0] eq "bit"} {
    opt_design
    place_design
    route_design
    report_timing_summary -file $out/timing.rpt
    write_bitstream -force $out/top_scan.bit
}
