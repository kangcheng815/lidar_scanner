# Non-project build of the stepper bring-up (28BYJ-48 on PMOD JC) for the Nexys A7-100T.
#   cd build ; vivado -mode batch -source build_motor.tcl            (synthesis + reports)
#   cd build ; vivado -mode batch -source build_motor.tcl -tclargs bit   (also place, route, bitstream)
# Then load it: vivado -mode batch -source program_motor.tcl
set root [file normalize [file dirname [info script]]/..]
set out  $root/build/out_motor
file mkdir $out

read_verilog [list $root/rtl/top_motor.v $root/rtl/stepper_ctrl.v \
    $root/rtl/bin2bcd16.v $root/rtl/seg7_driver.v]
read_xdc $root/constr/nexys_a7_motor.xdc

synth_design -top top_motor -part xc7a100tcsg324-1
report_utilization -file $out/util_synth.rpt
report_timing_summary -file $out/timing_synth.rpt

if {[lindex $argv 0] eq "bit"} {
    opt_design
    place_design
    route_design
    report_utilization -file $out/util_route.rpt
    report_timing_summary -file $out/timing_route.rpt
    write_bitstream -force $out/top_motor.bit
}
