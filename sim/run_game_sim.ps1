# Runs the game simulations with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_game_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.
#
#   ps2_mouse   PS/2 host against a mouse model (init, packets, resync)
#   game_round  a full hide-and-seek round on game_core
#   game_wall   wall collision and sliding
#   model       every dumped frame compared pixel for pixel with tools/game_model.py
#
# Frames and VGA captures are left in sim\out as PNG.

$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'D:\Xilinx\Vivado\2024.2\bin' }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
$tools = Join-Path $sim '..\tools'
Set-Location $sim

python "$tools\make_room.py"
if ($LASTEXITCODE -ne 0) { throw 'make_room.py failed' }
python "$tools\gen_tables.py"
if ($LASTEXITCODE -ne 0) { throw 'gen_tables.py failed' }

New-Item -ItemType Directory -Force out | Out-Null
Remove-Item out\game_s*.txt, out\game_s*.png, out\vga_*.txt, out\vga_*.png -ErrorAction SilentlyContinue

& "$viv\xvlog.bat" --nolog "$rtl\ram_qvga.v" "$rtl\pt_rom.v" "$rtl\game_render.v" "$rtl\vga_game.v" "$rtl\game_core.v" "$rtl\ps2_mouse.v" `
    "$sim\tb_game_core.v" "$sim\tb_ps2_mouse.v" | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'xvlog failed' }

$runs = @(
    @{ top = 'tb_ps2_mouse';  name = 'ps2_mouse'  },
    @{ top = 'tb_game_round'; name = 'game_round' },
    @{ top = 'tb_game_wall';  name = 'game_wall'  }
)

$fail = 0
foreach ($r in $runs) {
    & "$viv\xelab.bat" --nolog --debug off $r.top -s $r.name | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "xelab failed for $($r.name)" }
    $out = & "$viv\xsim.bat" --nolog $r.name -R 2>&1 | Out-String
    $line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL|CHECK FAILED)' }) -join "`n"
    if (-not $line) { $line = "FAIL: no result line`n$out" }
    "{0,-12} {1}" -f $r.name, $line
    if ($line -notmatch '(?m)^PASS') { $fail++ }
}

$line = (python "$sim\check_game.py" | Out-String).Trim()
"{0,-12} {1}" -f 'model', $line
if ($line -notmatch '(?m)^PASS') { $fail++ }

# the raw dumps are large; the PNGs are what is worth keeping
Remove-Item out\game_s*.txt, out\vga_*.txt -ErrorAction SilentlyContinue
# xvlog/xelab leave these behind in the working directory
Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue

if ($fail -gt 0) { Write-Host "$fail run(s) FAILED"; exit 1 } else { Write-Host 'ALL PASS' }
