# Runs the stepper bring-up simulation with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_motor_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.
#
#   top_motor   buttons, target arithmetic, shorter-way moves, a full turn with
#               every displayed angle checked, jog, coils off, reset
# Takes well under a minute.

$ErrorActionPreference = 'Continue'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'D:\Xilinx\Vivado\2024.2\bin' }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
Set-Location $sim

& "$viv\xvlog.bat" --nolog "$rtl\stepper_ctrl.v" "$rtl\top_motor.v" "$rtl\bin2bcd16.v" "$rtl\seg7_driver.v" `
    "$sim\tb_top_motor.v" | Out-Null
if ($LASTEXITCODE -ne 0) { Write-Host 'FAIL: xvlog failed'; exit 1 }
& "$viv\xelab.bat" --nolog --debug off tb_top_motor -s top_motor | Out-Null
if ($LASTEXITCODE -ne 0) { Write-Host 'FAIL: xelab failed'; exit 1 }
$out = & "$viv\xsim.bat" --nolog top_motor -R 2>&1 | Out-String
$line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL)' }) -join "`n"
if (-not $line) { $line = "FAIL: no result line`n$out" }
"{0,-12} {1}" -f 'top_motor', $line

# xvlog/xelab leave these behind in the working directory
Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue

if ($line -notmatch '(?m)^PASS') { exit 1 } else { Write-Host 'ALL PASS' }
