# Vivado batch. Pass "ip" for generation only or "bit" for implementation.
set root [file normalize [file dirname [info script]]/..]
set out $root/build/out_scan
file mkdir $out
create_project -force scanner $out/board -part xc7a100tcsg324-1
set board $::env(XILINX_VIVADO)/data/boards/board_files/nexys-a7-100t/D.0/1.3
create_ip -name mig_7series -vendor xilinx.com -module_name scan_ddr
set_property CONFIG.XML_INPUT_FILE [file normalize $board/mig.prj] [get_ips scan_ddr]
set_property generate_synth_checkpoint false [get_files scan_ddr.xci]
generate_target all [get_ips scan_ddr]
if {[lindex $argv 0] eq "ip"} {exit}
add_files [glob $root/rtl/scan/*.sv]
add_files [list $root/rtl/uart_rx.v $root/rtl/ld14p_parser.v $root/rtl/stepper_ctrl.v $root/data/scan.mem]
add_files -fileset constrs_1 $root/constr/nexys_a7_scan.xdc
set_property top top_scan [current_fileset]
synth_design -top top_scan -part xc7a100tcsg324-1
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
