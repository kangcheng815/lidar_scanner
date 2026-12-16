#!/usr/bin/env bash
# Milestone-1 simulations with Icarus Verilog (macOS / Ubuntu).
# Mirrors run_sim.ps1, which uses Vivado xsim: keep the two run lists in step.
# Usage (from any directory):  bash sim/run_sim.sh
# Set PYTHON to override the interpreter (default: .venv if present, else python3).
set -u
cd "$(dirname "$0")" || exit 1

for tool in iverilog vvp; do
    command -v "$tool" >/dev/null || { echo "ERROR: $tool not found (install Icarus Verilog)"; exit 1; }
done
if [ -z "${PYTHON:-}" ]; then
    if [ -x ../.venv/bin/python ]; then PYTHON=../.venv/bin/python; else PYTHON=python3; fi
fi

build=$(mktemp -d) || exit 1
trap 'rm -rf "$build"' EXIT
fail=0

SRC="../rtl/uart_rx.v ../rtl/ld14p_parser.v ../rtl/bin2bcd16.v ../rtl/seg7_driver.v ../rtl/top_m1.v"

# run NAME TOP [PARAM=VALUE]
run() {
    local name=$1 top=$2 gen=${3:-} out line
    if ! out=$(iverilog -g2012 -s "$top" ${gen:+"-P$top.$gen"} -o "$build/$name.vvp" $SRC "$top.v" 2>&1); then
        line="FAIL: compile failed
$out"
    else
        out=$(vvp -n "$build/$name.vvp" 2>&1)
        line=$(printf '%s\n' "$out" | grep -E '^(PASS|FAIL)')
        [ -n "$line" ] || line="FAIL: no result line
$out"
    fi
    printf '%-26s %s\n' "$name" "$line"
    if ! printf '%s\n' "$line" | grep -q '^PASS' || printf '%s\n' "$line" | grep -q '^FAIL'; then
        fail=$((fail + 1))
    fi
}

parser_runs() {  # prefix
    run "$1_parser_gap40" tb_ld14p_parser GAP=40
    run "$1_parser_gap6"  tb_ld14p_parser GAP=6
    run "$1_uart_nominal" tb_uart_parser  BAUD_PPM=0
}

run bin2bcd16 tb_bin2bcd16

"$PYTHON" gen_vectors.py || { echo "ERROR: gen_vectors.py failed (synthetic)"; exit 1; }
parser_runs synthetic
run synthetic_uart_slow2.5pct tb_uart_parser BAUD_PPM=25000
run synthetic_uart_fast2.5pct tb_uart_parser BAUD_PPM=-25000
run synthetic_uart_glitch210ns tb_uart_parser GLITCH_NS=210
run synthetic_uart_glitch400ns tb_uart_parser GLITCH_NS=400
run synthetic_top_m1_usb_uart tb_top_m1 SRC=0
run synthetic_top_m1_jd1      tb_top_m1 SRC=1

"$PYTHON" gen_vectors.py --capture data/ld14p_real.bin --uart-prefix 6000 --top-prefix 14000 \
    || { echo "ERROR: gen_vectors.py failed (real)"; exit 1; }
parser_runs real
run real_top_m1_jd1 tb_top_m1 SRC=1

if [ "$fail" -gt 0 ]; then echo "$fail run(s) FAILED"; exit 1; else echo "ALL PASS"; fi
