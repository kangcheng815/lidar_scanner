# Non-project build of the game for the Nexys A7-100T.
#   cd build ; vivado -mode batch -source build_game.tcl            (synthesis + reports)
#   cd build ; vivado -mode batch -source build_game.tcl -tclargs bit   (also place, route, bitstream)
# Run tools/make_room.py (or ply_to_mem.py) and tools/gen_tables.py first.
set root [file normalize [file dirname [info script]]/..]
set out  $root/build/out_game
file mkdir $out

read_verilog [list $root/rtl/top_game.v $root/rtl/game_core.v $root/rtl/game_render.v \
    $root/rtl/vga_game.v $root/rtl/ram_qvga.v $root/rtl/pt_rom.v $root/rtl/ps2_mouse.v $root/rtl/seg7_driver.v $root/rtl/bin2bcd16.v]
read_mem [list $root/data/room_0.mem $root/data/room_1.mem $root/data/room_2.mem $root/data/room_3.mem     $root/data/body.mem $root/data/sin1024.mem $root/data/splat_span.mem]
read_xdc $root/constr/nexys_a7_game.xdc

synth_design -top top_game -part xc7a100tcsg324-1
report_utilization -file $out/util_synth.rpt
report_timing_summary -file $out/timing_synth.rpt

if {[lindex $argv 0] eq "bit"} {
    opt_design
    place_design
    route_design
    report_utilization -file $out/util_route.rpt
    report_timing_summary -file $out/timing_route.rpt
    write_bitstream -force $out/top_game.bit
}
