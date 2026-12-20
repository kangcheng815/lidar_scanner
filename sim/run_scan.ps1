param([switch]$Full)
# Isolate all generated files from the legacy regression suites.
$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
$folder = if ($Full) { 'out/scan' } else { 'out/scan_quick' }
$work = Join-Path $PSScriptRoot $folder
New-Item -ItemType Directory -Force -Path $work | Out-Null
Push-Location $work
try {
    $options = @()
    if ($Full) { $options += '--full' }
    python "$root/tools/scene_model.py" @options
    if ($LASTEXITCODE) { throw "Reference generation failed" }
    $files = (Get-ChildItem "$root/rtl/scan/*.sv" -Exclude top_scan.sv).FullName
    & "$viv/xvlog.bat" --nolog --sv -i . "$root/rtl/stepper_ctrl.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" @files "$root/sim/tb_scan.sv" "$root/sim/tb_scan_edges.sv"
    if ($LASTEXITCODE) { throw "Compilation failed" }
    foreach ($top in @('tb_scan_edges', 'tb_scan')) {
        & "$viv/xelab.bat" --nolog $top -s $top
        if ($LASTEXITCODE) { throw "Elaboration failed for $top" }
        $result = & "$viv/xsim.bat" --nolog $top -R
        $result
        if ($LASTEXITCODE -or !($result -match '^PASS ')) { throw "Simulation failed for $top" }
    }
    python "$root/tools/scan_to_ply.py" --hex rtl_room.hex --out rtl_room.ply
    if ($LASTEXITCODE) { throw "PLY conversion failed" }
} finally {
    Pop-Location
}
