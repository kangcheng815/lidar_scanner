# Non-project build of the LD14P USB bridge (top_usb) for the Nexys A7-100T.
#   cd build ; vivado -mode batch -source build_usb.tcl            (synthesis + reports)
#   cd build ; vivado -mode batch -source build_usb.tcl -tclargs bit   (also place, route, bitstream)
# Then load it: vivado -mode batch -source program_usb.tcl
set root [file normalize [file dirname [info script]]/..]
set out  $root/build/out_usb
file mkdir $out

read_verilog [list $root/rtl/top_usb.v $root/rtl/top_m1.v $root/rtl/uart_rx.v $root/rtl/uart_tx.v \
    $root/rtl/ld14p_parser.v $root/rtl/bin2bcd16.v $root/rtl/seg7_driver.v]
read_xdc $root/constr/nexys_a7_usb.xdc

synth_design -top top_usb -part xc7a100tcsg324-1
report_utilization -file $out/util_synth.rpt
report_timing_summary -file $out/timing_synth.rpt

if {[lindex $argv 0] eq "bit"} {
    opt_design
    place_design
    route_design
    report_utilization -file $out/util_route.rpt
    report_timing_summary -file $out/timing_route.rpt
    write_bitstream -force $out/top_usb.bit
}
