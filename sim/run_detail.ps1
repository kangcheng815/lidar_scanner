$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'C:\Xilinx\Vivado\2024.2\bin' }
$root = Split-Path $PSScriptRoot
python "$root/sim/preview_live.py"
if ($LASTEXITCODE) { throw 'Preview generation failed' }
Push-Location "$root/sim/out/preview"
try {
    Copy-Item "$root/data/splat_span.mem","$root/data/sin1024.mem" .
    & "$viv/xvlog.bat" --nolog "$root/rtl/ram_qvga.v" "$root/rtl/game_render.v"
    if ($LASTEXITCODE) { throw 'Renderer compilation failed' }
    & "$viv/xvlog.bat" --nolog --sv "$root/rtl/mock/scene_vga.sv" "$root/sim/tb_detail.sv"
    if ($LASTEXITCODE) { throw 'Detail test compilation failed' }
    & "$viv/xelab.bat" --nolog tb_detail -s detail
    if ($LASTEXITCODE) { throw 'Detail elaboration failed' }
    $result = & "$viv/xsim.bat" --nolog detail -R
    $result
    if ($LASTEXITCODE -or !($result -match '^PASS detail:')) { throw 'Detail simulation failed' }
} finally {
    Pop-Location
}
