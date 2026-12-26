# Non-project build of the OV7670 photo ring (top_ring) for the Nexys A7-100T.
#   cd build ; vivado -mode batch -source build_ring.tcl            (synthesis + reports)
#   cd build ; vivado -mode batch -source build_ring.tcl -tclargs bit   (also place, route, bitstream)
# Then load it: vivado -mode batch -source program_ring.tcl
set root [file normalize [file dirname [info script]]/..]
set out  $root/build/out_ring
file mkdir $out

read_verilog [list $root/rtl/vga_game.v $root/rtl/stepper_ctrl.v $root/rtl/uart_tx.v \
    $root/rtl/seg7_driver.v $root/rtl/bin2bcd16.v]
read_verilog -sv [list $root/rtl/camera/sccb_master.sv $root/rtl/camera/ov7670_init.sv \
    $root/rtl/camera/dvp_rx.sv $root/rtl/camera/cam_frame_buf.sv $root/rtl/camera/top_ring.sv]
read_xdc $root/constr/nexys_a7_ring.xdc

synth_design -top top_ring -part xc7a100tcsg324-1
report_utilization -file $out/util_synth.rpt
report_timing_summary -file $out/timing_synth.rpt

if {[lindex $argv 0] eq "bit"} {
    opt_design
    place_design
    route_design
    report_utilization -file $out/util_route.rpt
    report_timing_summary -file $out/timing_route.rpt
    write_bitstream -force $out/top_ring.bit
}
