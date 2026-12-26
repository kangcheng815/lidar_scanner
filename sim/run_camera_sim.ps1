# Runs the OV7670 camera-path simulations with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_camera_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.
# Mirrors run_camera_sim.sh (Icarus): keep the two run lists in step.
#
#   cam_sccb  ov7670_init + sccb_master vs an SCCB slave model
#   cam_dvp   dvp_rx + cam_frame_buf vs a DVP camera model, with injected faults
#   cam_top   top_camera end to end; the captured frame is left in sim\out\cam_top.ppm
#   ring      top_ring: a 3-photo ring decoded from the UART line (slow)

$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2024.2\bin" }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
Set-Location $sim
New-Item -ItemType Directory -Force out | Out-Null

& "$viv\xvlog.bat" --nolog "$rtl\vga_game.v" "$rtl\stepper_ctrl.v" "$rtl\uart_tx.v" "$rtl\seg7_driver.v" `
    "$rtl\bin2bcd16.v" | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'xvlog failed (Verilog modules)' }
& "$viv\xvlog.bat" --nolog -sv "$rtl\camera\sccb_master.sv" "$rtl\camera\ov7670_init.sv" "$rtl\camera\dvp_rx.sv" `
    "$rtl\camera\cam_frame_buf.sv" "$rtl\camera\top_camera.sv" "$rtl\camera\top_ring.sv" `
    "$sim\tb_camera.sv" "$sim\tb_ring.sv" | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'xvlog failed (camera)' }

$runs = @(
    @{ top = 'tb_cam_sccb'; name = 'cam_sccb' },
    @{ top = 'tb_cam_dvp';  name = 'cam_dvp'  },
    @{ top = 'tb_cam_top';  name = 'cam_top'  },
    @{ top = 'tb_ring';     name = 'ring'     }
)

$fail = 0
foreach ($r in $runs) {
    & "$viv\xelab.bat" --nolog --debug off $r.top -s $r.name | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "xelab failed for $($r.name)" }
    $out = & "$viv\xsim.bat" --nolog $r.name -R 2>&1 | Out-String
    $line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL)|check failed|got ' }) -join "`n"
    if ($line -notmatch '(?m)^(PASS|FAIL)') { $line = "FAIL: no result line`n$out" }
    "{0,-10} {1}" -f $r.name, $line
    if ($line -notmatch '(?m)^PASS') { $fail++ }
}

Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue
if ($fail -gt 0) { Write-Host "$fail run(s) FAILED"; exit 1 } else { Write-Host 'ALL PASS' }
