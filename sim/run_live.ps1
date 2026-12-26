# -Fine tests the slow build: 0.25 degree stations, three LiDAR turns each.
param([switch]$Fine)
$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } elseif (Test-Path 'D:\Xilinx\Vivado\2024.2\bin') { 'D:\Xilinx\Vivado\2024.2\bin' } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
$work = Join-Path $PSScriptRoot $(if ($Fine) { 'out/live_fine' } else { 'out/live' })
$mode = @(if ($Fine) { '--fine' })
$define = @(if ($Fine) { '-d', 'FINE_SCAN' })
New-Item -ItemType Directory -Force -Path $work | Out-Null
Push-Location $work
try {
    python "$root/sim/check_live.py" @mode
    if ($LASTEXITCODE) { throw 'Reference generation failed' }
    python "$root/sim/check_align.py"
    if ($LASTEXITCODE) { throw 'Alignment reference generation failed' }
    Copy-Item "$root/data/splat_span.mem","$root/data/live.mem","$root/data/live_fine.mem","$root/data/sin1024.mem","$root/data/ld14p_shift.mem","$root/data/sin8192.mem" .
    $files = (Get-ChildItem "$root/rtl/scan/*.sv" -Exclude top_scan.sv).FullName
    & "$viv/xvlog.bat" --nolog "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" "$root/rtl/stepper_ctrl.v"
    if ($LASTEXITCODE) { throw 'Verilog compilation failed' }
    & "$viv/xvlog.bat" --nolog --sv @define -i . @files "$root/rtl/mock/scene_vga.sv" "$root/sim/tb_live.sv" "$root/sim/tb_travel.sv" "$root/sim/tb_mount.sv" "$root/sim/tb_keys.sv" "$root/sim/tb_density.sv" "$root/sim/tb_filter.sv" "$root/sim/tb_height.sv" "$root/sim/tb_pose.sv" "$root/sim/tb_align.sv" "$root/sim/tb_gate.sv" "$root/sim/tb_rewind.sv"
    if ($LASTEXITCODE) { throw 'SystemVerilog compilation failed' }
    # The benches do not contain the top level. At least compile all its variants.
    foreach ($variant in @(@(), @('-d','MOCK_BOARD'), @('-d','LIVE_BOARD'), @('-d','LIVE_BOARD','-d','FINE_SCAN'))) {
        & "$viv/xvlog.bat" --nolog --sv --work top @variant "$root/rtl/scan/top_scan.sv"
        if ($LASTEXITCODE) { throw "top_scan compilation failed: $variant" }
    }
    foreach ($top in @('tb_gate','tb_rewind','tb_filter','tb_keys','tb_mount','tb_travel','tb_density','tb_height','tb_pose','tb_live','tb_align')) {
        & "$viv/xelab.bat" --nolog $top -s $top
        if ($LASTEXITCODE) { throw "Elaboration failed for $top" }
        $result = & "$viv/xsim.bat" --nolog $top -R
        $result
        if ($LASTEXITCODE -or !($result -match "^PASS $($top.Substring(3)):")) { throw "Simulation failed for $top" }
    }
    # The same bench again on the two SW3 sequences.
    foreach ($case in @('redo_first','redo_full')) {
        Copy-Item *.mem $case -Exclude align_poses.mem
        Push-Location $case
        try {
            & "$viv/xvlog.bat" --nolog "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" "$root/rtl/stepper_ctrl.v"
            if ($LASTEXITCODE) { throw "Verilog compilation failed for $case" }
            & "$viv/xvlog.bat" --nolog --sv -d REDO -i . @files "$root/rtl/mock/scene_vga.sv" "$root/sim/tb_align.sv"
            if ($LASTEXITCODE) { throw "Compilation failed for $case" }
            & "$viv/xelab.bat" --nolog tb_align -s tb_align
            if ($LASTEXITCODE) { throw "Elaboration failed for $case" }
            $result = & "$viv/xsim.bat" --nolog tb_align -R
            $result
            if ($LASTEXITCODE -or !($result -match '^PASS align:')) { throw "Simulation failed for $case" }
        } finally {
            Pop-Location
        }
    }
    python "$root/sim/check_live.py" --check @mode
    if ($LASTEXITCODE) { throw 'Frame comparison failed' }
    python "$root/sim/check_align.py" --check
    if ($LASTEXITCODE) { throw 'Alignment frame comparison failed' }
} finally {
    Pop-Location
}
