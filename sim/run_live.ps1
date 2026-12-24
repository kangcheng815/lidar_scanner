# -Fine tests the slow build: 0.25 degree stations, three LiDAR turns each.
param([switch]$Fine)
$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
$work = Join-Path $PSScriptRoot $(if ($Fine) { 'out/live_fine' } else { 'out/live' })
$mode = @(if ($Fine) { '--fine' })
$define = @(if ($Fine) { '-d', 'FINE_SCAN' })
New-Item -ItemType Directory -Force -Path $work | Out-Null
Push-Location $work
try {
    python "$root/sim/check_live.py" @mode
    if ($LASTEXITCODE) { throw 'Reference generation failed' }
    Copy-Item "$root/data/splat_span.mem","$root/data/live.mem","$root/data/live_fine.mem","$root/data/sin1024.mem" .
    $files = (Get-ChildItem "$root/rtl/scan/*.sv" -Exclude top_scan.sv).FullName
    & "$viv/xvlog.bat" --nolog "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" "$root/rtl/stepper_ctrl.v"
    if ($LASTEXITCODE) { throw 'Verilog compilation failed' }
    & "$viv/xvlog.bat" --nolog --sv @define -i . @files "$root/rtl/mock/scene_vga.sv" "$root/sim/tb_live.sv" "$root/sim/tb_travel.sv" "$root/sim/tb_mount.sv" "$root/sim/tb_keys.sv" "$root/sim/tb_density.sv" "$root/sim/tb_filter.sv"
    if ($LASTEXITCODE) { throw 'SystemVerilog compilation failed' }
    foreach ($top in @('tb_filter','tb_keys','tb_mount','tb_travel','tb_density','tb_live')) {
        & "$viv/xelab.bat" --nolog $top -s $top
        if ($LASTEXITCODE) { throw "Elaboration failed for $top" }
        $result = & "$viv/xsim.bat" --nolog $top -R
        $result
        if ($LASTEXITCODE -or !($result -match "^PASS $($top.Substring(3)):")) { throw "Simulation failed for $top" }
    }
    python "$root/sim/check_live.py" --check @mode
    if ($LASTEXITCODE) { throw 'Frame comparison failed' }
} finally {
    Pop-Location
}
