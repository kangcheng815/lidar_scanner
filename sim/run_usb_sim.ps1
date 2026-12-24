# Runs the LD14P USB bridge simulations (rtl/top_usb.v) with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_usb_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.
#
# Uses the synthetic vectors of gen_vectors.py (4241 bytes, regenerated here).
#   nominal       LD14P at 230400, back to back: the PC gets every byte in order
#   fast2.5pct    LD14P 2.5 % fast with packet-like idle gaps: still no byte lost
#   slow2.5pct    LD14P 2.5 % slow, back to back
#   glitch210ns   210 ns glitches in every bit (as measured on the PMOD line)
#   overflow      LD14P 2.5 % fast, back to back: the FIFO must overflow, LED[7]
#                 turn on, and the bytes that do arrive stay in order
# Every run also checks the PC -> LD14P Rx path (closed / open / closed with
# SW[15] off) and the milestone 1 readings inside.
# Takes a few minutes.

$ErrorActionPreference = 'Continue'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'D:\Xilinx\Vivado\2024.2\bin' }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
Set-Location $sim

function Invoke-SimRun($snap, $gen) {
    $genArgs = @()
    foreach ($g in $gen) { $genArgs += @('--generic_top', "`"$g`"") }
    $elab = & "$viv\xelab.bat" --nolog --debug off @genArgs tb_top_usb -s $snap 2>&1 | Out-String
    if ($LASTEXITCODE -ne 0) { $line = "FAIL: xelab failed`n$elab" }
    else {
        $out = & "$viv\xsim.bat" --nolog $snap -R 2>&1 | Out-String
        $line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL)' }) -join "`n"
        if (-not $line) { $line = "FAIL: no result line`n$out" }
    }
    Write-Host ("{0,-20} {1}" -f $snap, $line)
    return ($line -match '^PASS' -and $line -notmatch '(?m)^FAIL')
}

$fail = 0
try {
    python gen_vectors.py
    if ($LASTEXITCODE -ne 0) { throw 'gen_vectors.py failed' }
    & "$viv\xvlog.bat" --nolog "$rtl\uart_rx.v" "$rtl\uart_tx.v" "$rtl\ld14p_parser.v" "$rtl\bin2bcd16.v" `
        "$rtl\seg7_driver.v" "$rtl\top_m1.v" "$rtl\top_usb.v" "$sim\tb_top_usb.v" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'xvlog failed' }

    $runs = @(
        @{ name = 'usb_nominal';     gen = @() },
        @{ name = 'usb_fast2.5pct';  gen = @('BAUD_PPM=-25000', 'GAP_BITS=20') },
        @{ name = 'usb_slow2.5pct';  gen = @('BAUD_PPM=25000') },
        @{ name = 'usb_glitch210ns'; gen = @('GLITCH_NS=210') },
        @{ name = 'usb_overflow';    gen = @('BAUD_PPM=-25000', 'OVF=1') }
    )
    foreach ($r in $runs) {
        if (-not (Invoke-SimRun $r.name $r.gen)) { $fail++ }
    }
}
catch {
    Write-Host "ERROR: $_"
    $fail++
}
finally {
    Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue
}

if ($fail -gt 0) { Write-Host "$fail run(s) FAILED"; exit 1 } else { Write-Host 'ALL PASS' }
