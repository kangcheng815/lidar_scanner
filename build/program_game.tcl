# Loads the game onto a Nexys A7-100T connected by USB (the PROG/UART port, J6).
#   cd build ; vivado -mode batch -source program_game.tcl
#       JTAG: runs at once, lost when the board is powered off
#   cd build ; vivado -mode batch -source program_game.tcl -tclargs flash
#       also writes the on-board QSPI flash, so the board boots the game by
#       itself (set the MODE jumper JP1 to QSPI)
# Build first: vivado -mode batch -source build_game.tcl -tclargs bit
set root [file normalize [file dirname [info script]]/..]
set bit  $root/build/out_game/top_game.bit
if {![file exists $bit]} { error "no $bit - run build_game.tcl -tclargs bit first" }

open_hw_manager
connect_hw_server -allow_non_jtag
set targets [get_hw_targets -quiet]
if {[llength $targets] == 0} {
    error "no board found: check the USB cable on the PROG/UART port and that the power switch is on"
}
open_hw_target [lindex $targets 0]
set dev [lindex [get_hw_devices xc7a100t_0] 0]
current_hw_device $dev

if {[lindex $argv 0] eq "flash"} {
    set mcs $root/build/out_game/top_game.mcs
    write_cfgmem -force -format mcs -size 16 -interface SPIx4 \
        -loadbit "up 0x00000000 $bit" -file $mcs
    create_hw_cfgmem -hw_device $dev [lindex [get_cfgmem_parts {s25fl128sxxxxxx0-spi-x1_x2_x4}] 0]
    set mem [get_property PROGRAM.HW_CFGMEM $dev]
    set_property PROGRAM.FILES [list $mcs] $mem
    set_property PROGRAM.ADDRESS_RANGE {use_file} $mem
    set_property PROGRAM.ERASE  1 $mem
    set_property PROGRAM.CFG_PROGRAM 1 $mem
    set_property PROGRAM.VERIFY 1 $mem
    set_property PROGRAM.BLANK_CHECK 0 $mem
    set_property PROGRAM.UNUSED_PIN_TERMINATION {pull-none} $mem
    create_hw_bitstream -hw_device $dev [get_property PROGRAM.HW_CFGMEM_BITFILE $dev]
    program_hw_devices $dev
    program_hw_cfgmem -hw_cfgmem $mem
    puts "flash written; the board now boots the game at power-on (JP1 = QSPI)"
    boot_hw_device $dev
} else {
    set_property PROGRAM.FILE $bit $dev
    program_hw_devices $dev
    puts "game loaded over JTAG"
}
close_hw_target
disconnect_hw_server
