# Colour pipeline benches: point_color against tools/color_model.py in four settings,
# and photo_store with a camera model (tb_photo).
$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } elseif (Test-Path 'D:\Xilinx\Vivado\2024.2\bin') { 'D:\Xilinx\Vivado\2024.2\bin' } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
$work = Join-Path $PSScriptRoot 'out/color'
New-Item -ItemType Directory -Force -Path $work | Out-Null
Push-Location $work
try {
    & "$viv/xvlog.bat" --nolog --sv "$root/rtl/scan/point_color.sv" "$root/sim/tb_color.sv"
    if ($LASTEXITCODE) { throw 'point_color compilation failed' }
    & "$viv/xelab.bat" --nolog tb_color -s tb_color
    if ($LASTEXITCODE) { throw 'tb_color elaboration failed' }
    $cases = @(
        @('--yaw', '90'),
        @('--yaw', '200', '--clockwise'),
        @('--yaw', '-37.5', '--rotate-ccw', '--seed', '2'),
        @('--yaw', '311', '--clockwise', '--rotate-ccw', '--seed', '3'))
    foreach ($case in $cases) {
        python "$root/tools/color_model.py" gen @case
        if ($LASTEXITCODE) { throw "Reference generation failed: $case" }
        & "$viv/xsim.bat" --nolog tb_color -R
        if ($LASTEXITCODE) { throw "tb_color failed: $case" }
        python "$root/tools/color_model.py" check
        if ($LASTEXITCODE) { throw "Colour check failed: $case" }
    }
    if (Test-Path "$root/sim/tb_photo.sv") {
        & "$viv/xvlog.bat" --nolog --sv "$root/rtl/camera/sccb_master.sv" "$root/rtl/camera/ov7670_init.sv" "$root/rtl/camera/dvp_rx.sv" "$root/rtl/camera/photo_store.sv" "$root/sim/tb_camera.sv" "$root/sim/tb_photo.sv"
        if ($LASTEXITCODE) { throw 'photo_store compilation failed' }
        & "$viv/xelab.bat" --nolog tb_photo -s tb_photo
        if ($LASTEXITCODE) { throw 'tb_photo elaboration failed' }
        $result = & "$viv/xsim.bat" --nolog tb_photo -R
        $result
        if ($LASTEXITCODE -or !($result -match '^PASS photo:')) { throw 'tb_photo failed' }
    }
    # The colour top level, compiled with everything it instantiates.
    $scan = (Get-ChildItem "$root/rtl/scan/*.sv").FullName
    & "$viv/xvlog.bat" --nolog --work top "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" "$root/rtl/stepper_ctrl.v" "$root/rtl/bin2bcd16.v" "$root/rtl/seg7_driver.v"
    if ($LASTEXITCODE) { throw 'Verilog compilation failed' }
    & "$viv/xvlog.bat" --nolog --sv --work top -d LIVE_BOARD -d FINE_SCAN -d COLOR_SCAN @scan "$root/rtl/mock/scene_vga.sv" "$root/rtl/mock/lidar_monitor.sv" "$root/rtl/camera/sccb_master.sv" "$root/rtl/camera/ov7670_init.sv" "$root/rtl/camera/dvp_rx.sv" "$root/rtl/camera/photo_store.sv"
    if ($LASTEXITCODE) { throw 'Colour top level compilation failed' }
} finally {
    Pop-Location
}
