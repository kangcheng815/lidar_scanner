#!/usr/bin/env bash
# OV7670 camera-path simulations with Icarus Verilog (macOS / Ubuntu).
# Mirrors run_camera_sim.ps1, which uses Vivado xsim: keep the two run lists in step.
# Usage (from any directory):  bash sim/run_camera_sim.sh
#
#   cam_sccb  ov7670_init + sccb_master vs an SCCB slave model (protocol, timing,
#             ID read, register table, colour bars, missing camera)
#   cam_dvp   dvp_rx + cam_frame_buf vs a DVP camera model (good frames bit-exact,
#             short/long/odd lines, missing/extra lines, VSYNC mid-line)
#   cam_top   top_camera end to end; the captured frame is left in sim/out/cam_top.ppm
#   ring      top_ring: a 3-photo ring decoded from the UART line (slow)
set -u
cd "$(dirname "$0")" || exit 1
command -v iverilog >/dev/null || { echo "ERROR: iverilog not found (brew install icarus-verilog)"; exit 1; }

mkdir -p out
build=$(mktemp -d) || exit 1
trap 'rm -rf "$build"' EXIT
fail=0

SRC="../rtl/camera/sccb_master.sv ../rtl/camera/ov7670_init.sv ../rtl/camera/dvp_rx.sv
     ../rtl/camera/cam_frame_buf.sv ../rtl/camera/top_camera.sv ../rtl/camera/top_ring.sv ../rtl/vga_game.v
     ../rtl/stepper_ctrl.v ../rtl/uart_tx.v ../rtl/seg7_driver.v ../rtl/bin2bcd16.v"

# run NAME TOP
run() {
    local name=$1 top=$2 out line
    # "sorry: constant selects in always_*" is an Icarus limitation note, not an error
    if ! out=$(iverilog -g2012 -s "$top" -o "$build/$name.vvp" $SRC tb_camera.sv tb_ring.sv 2>&1); then
        line="FAIL: compile failed
$out"
    else
        out=$(vvp -n "$build/$name.vvp" 2>&1)
        line=$(printf '%s\n' "$out" | grep -E '^(PASS|FAIL)|check failed|got ')
        printf '%s\n' "$line" | grep -q '^\(PASS\|FAIL\)' || line="FAIL: no result line
$out"
    fi
    printf '%-10s %s\n' "$name" "$line"
    printf '%s\n' "$line" | grep -q '^PASS' || fail=$((fail + 1))
}

run cam_sccb tb_cam_sccb
run cam_dvp  tb_cam_dvp
run cam_top  tb_cam_top
run ring     tb_ring

if [ "$fail" -gt 0 ]; then echo "$fail run(s) FAILED"; exit 1; else echo "ALL PASS"; fi
