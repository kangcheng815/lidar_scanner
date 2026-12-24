$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
python "$root/sim/evaluate_filter.py"
if ($LASTEXITCODE) { throw 'Benchmark generation failed' }
Push-Location "$root/sim/out/filter"
try {
    & "$viv/xvlog.bat" --nolog --sv "$root/rtl/scan/range_filter.sv" "$root/sim/tb_filter_full.sv"
    if ($LASTEXITCODE) { throw 'Filter compilation failed' }
    & "$viv/xelab.bat" --nolog tb_filter_full -s full_filter
    if ($LASTEXITCODE) { throw 'Filter elaboration failed' }
    $result = & "$viv/xsim.bat" --nolog full_filter -R
    $result
    if ($LASTEXITCODE -or !($result -match '^PASS filter_full:')) { throw 'Filter simulation failed' }
} finally {
    Pop-Location
}
