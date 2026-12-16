# Runs all milestone-1 simulations with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.
#
#   bin2bcd16  every 16-bit value through the display's binary-to-BCD converter
# Then two vector sets, each written by gen_vectors.py into sim\vectors:
#   synthetic  hand-made edge cases (bad CRC, resync, angle wrap, range errors,
#              edges of top_m1's 0 deg window)
#   real       sim\data\ld14p_real.bin, 160 kB recorded from the LD14P
# Every point the RTL parser emits is compared with tools/ld14p_model.py; the
# top_m1 runs also check the 0 deg readings, the 7-segment display and LEDs.
# Takes 2-5 minutes; the bit-level runs of real data are the slow part.

# 'Continue': under 'Stop', PowerShell 5.1 turns any stderr line of a native tool
# into an exception. Failures are caught through exit codes and result lines.
$ErrorActionPreference = 'Continue'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'D:\Xilinx\Vivado\2024.2\bin' }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
Set-Location $sim

function Invoke-SimRun($snap, $top, $gen) {
    # quoted: cmd.exe would split GAP=40 at the '=' on its way into xelab.bat
    $genArgs = if ($gen) { @('--generic_top', "`"$gen`"") } else { @() }
    $elab = & "$viv\xelab.bat" --nolog --debug off @genArgs $top -s $snap 2>&1 | Out-String
    if ($LASTEXITCODE -ne 0) { $line = "FAIL: xelab failed`n$elab" }
    else {
        $out = & "$viv\xsim.bat" --nolog $snap -R 2>&1 | Out-String
        $line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL)' }) -join "`n"
        if (-not $line) { $line = "FAIL: no result line`n$out" }
    }
    Write-Host ("{0,-26} {1}" -f $snap, $line)
    return ($line -match '^PASS' -and $line -notmatch '(?m)^FAIL')
}

$fail = 0
try {
    & "$viv\xvlog.bat" --nolog "$rtl\uart_rx.v" "$rtl\ld14p_parser.v" "$rtl\bin2bcd16.v" "$rtl\seg7_driver.v" `
        "$rtl\top_m1.v" "$sim\tb_ld14p_parser.v" "$sim\tb_uart_parser.v" "$sim\tb_top_m1.v" `
        "$sim\tb_bin2bcd16.v" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'xvlog failed' }

    $parser = @(
        @{ top = 'tb_ld14p_parser'; gen = 'GAP=40';          name = 'parser_gap40' },
        @{ top = 'tb_ld14p_parser'; gen = 'GAP=6';           name = 'parser_gap6' },
        @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=0';      name = 'uart_nominal' },
        @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=25000';  name = 'uart_slow2.5pct' },
        @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=-25000'; name = 'uart_fast2.5pct' },
        @{ top = 'tb_uart_parser';  gen = 'GLITCH_NS=210';   name = 'uart_glitch210ns' },
        @{ top = 'tb_uart_parser';  gen = 'GLITCH_NS=400';   name = 'uart_glitch400ns' }
    )
    $top = @(
        @{ top = 'tb_top_m1'; gen = 'SRC=0'; name = 'top_m1_usb_uart' },
        @{ top = 'tb_top_m1'; gen = 'SRC=1'; name = 'top_m1_jd1' }
    )
    # bit-level runs of real data are slow (about 2 s per 1000 bytes), so the real
    # set skips what the synthetic set already covers: baud-rate tolerance and the
    # USB-UART input path
    $sets = @(
        @{ name = 'synthetic'; args = @();  runs = $parser + $top },
        @{ name = 'real'; args = @('--capture', (Join-Path $sim 'data\ld14p_real.bin'),
                                  '--uart-prefix', '6000', '--top-prefix', '14000');
           runs = $parser[0..2] + $top[1] }
    )

    $ok = Invoke-SimRun 'bin2bcd16' 'tb_bin2bcd16' $null
    if (-not $ok) { $fail++ }
    foreach ($s in $sets) {
        python gen_vectors.py @($s.args)
        if ($LASTEXITCODE -ne 0) { throw "gen_vectors.py failed for $($s.name)" }
        foreach ($r in $s.runs) {
            $ok = Invoke-SimRun "$($s.name)_$($r.name)" $r.top $r.gen
            if (-not $ok) { $fail++ }
        }
    }
}
catch {
    Write-Host "ERROR: $_"
    $fail++
}
finally {
    # xvlog/xelab leave these behind in the working directory
    Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue
}

if ($fail -gt 0) { Write-Host "$fail run(s) FAILED"; exit 1 } else { Write-Host 'ALL PASS' }
