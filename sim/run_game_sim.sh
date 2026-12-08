#!/usr/bin/env bash
# Game simulations with Icarus Verilog (macOS / Ubuntu).
# Mirrors run_game_sim.ps1, which uses Vivado xsim: keep the two run lists in step.
# Usage (from any directory):  bash sim/run_game_sim.sh
# Set PYTHON to override the interpreter (default: .venv if present, else python3).
# Like the PowerShell script, this regenerates the files in data/.
# Frames and VGA captures are left in sim/out as PNG.
set -u
cd "$(dirname "$0")" || exit 1

for tool in iverilog vvp; do
    command -v "$tool" >/dev/null || { echo "ERROR: $tool not found (install Icarus Verilog)"; exit 1; }
done
if [ -z "${PYTHON:-}" ]; then
    if [ -x ../.venv/bin/python ]; then PYTHON=../.venv/bin/python; else PYTHON=python3; fi
fi

"$PYTHON" ../tools/make_room.py  || { echo "ERROR: make_room.py failed"; exit 1; }
"$PYTHON" ../tools/gen_tables.py || { echo "ERROR: gen_tables.py failed"; exit 1; }

mkdir -p out
rm -f out/game_s*.txt out/game_s*.png out/vga_*.txt out/vga_*.png

build=$(mktemp -d) || exit 1
trap 'rm -rf "$build"' EXIT
fail=0

SRC="../rtl/ram_qvga.v ../rtl/pt_rom.v ../rtl/game_render.v ../rtl/vga_game.v ../rtl/game_core.v ../rtl/ps2_mouse.v"

report() {  # name result-lines
    printf '%-12s %s\n' "$1" "$2"
    if ! printf '%s\n' "$2" | grep -q '^PASS'; then fail=$((fail + 1)); fi
}

# run NAME TOP TESTBENCH-FILE
run() {
    local name=$1 top=$2 tb=$3 out line
    if ! out=$(iverilog -g2012 -s "$top" -o "$build/$name.vvp" $SRC "$tb" 2>&1); then
        line="FAIL: compile failed
$out"
    else
        out=$(vvp -n "$build/$name.vvp" 2>&1)
        line=$(printf '%s\n' "$out" | grep -E '^(PASS|FAIL|CHECK FAILED)')
        [ -n "$line" ] || line="FAIL: no result line
$out"
    fi
    report "$name" "$line"
}

run ps2_mouse  tb_ps2_mouse  tb_ps2_mouse.v
run game_round tb_game_round tb_game_core.v
run game_wall  tb_game_wall  tb_game_core.v

report model "$("$PYTHON" check_game.py 2>&1)"

# the raw dumps are large; the PNGs are what is worth keeping
rm -f out/game_s*.txt out/vga_*.txt

if [ "$fail" -gt 0 ]; then echo "$fail run(s) FAILED"; exit 1; else echo "ALL PASS"; fi
