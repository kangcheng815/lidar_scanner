# Full board replay, AXI stalls, renderer and physical VGA scanout.
$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
$work = Join-Path $PSScriptRoot 'out/mock/vga'
New-Item -ItemType Directory -Force -Path $work | Out-Null
Push-Location $work
try {
    python "$root/tools/mock_rom.py"
    if ($LASTEXITCODE) { throw 'ROM generation failed' }
    Copy-Item "$root/data/splat_span.mem" .
    $files = (Get-ChildItem "$root/rtl/scan/*.sv" -Exclude top_scan.sv).FullName
    $mock = (Get-ChildItem "$root/rtl/mock/*.sv").FullName
    & "$viv/xvlog.bat" --nolog "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v" "$root/rtl/uart_rx.v" "$root/rtl/ld14p_parser.v" "$root/rtl/stepper_ctrl.v"
    if ($LASTEXITCODE) { throw 'Verilog compilation failed' }
    & "$viv/xvlog.bat" --nolog --sv -i . -d MOCK_REPLAY @files @mock "$root/sim/tb_scan.sv"
    if ($LASTEXITCODE) { throw 'SystemVerilog compilation failed' }
    & "$viv/xelab.bat" --nolog tb_scan -s mock
    if ($LASTEXITCODE) { throw 'Elaboration failed' }
    $result = & "$viv/xsim.bat" --nolog mock -R
    $result
    if ($LASTEXITCODE -or !($result -match '^PASS mock:')) { throw 'Simulation failed' }
    python "$root/sim/check_mock.py"
    if ($LASTEXITCODE) { throw 'VGA comparison failed' }
} finally {
    Pop-Location
}
