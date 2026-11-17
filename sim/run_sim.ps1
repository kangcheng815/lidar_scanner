# Runs all milestone-1 simulations with Vivado xsim and reports PASS/FAIL.
# Usage (from any directory):  powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1
# Set $env:VIVADO_BIN if Vivado is not at the default path below.

$ErrorActionPreference = 'Stop'
$viv = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { 'D:\Xilinx\Vivado\2024.2\bin' }
$sim = $PSScriptRoot
$rtl = Join-Path $sim '..\rtl'
Set-Location $sim

python gen_vectors.py
if ($LASTEXITCODE -ne 0) { throw 'gen_vectors.py failed' }

$build = Join-Path $sim 'xsim_build'
New-Item -ItemType Directory -Force $build | Out-Null

& "$viv\xvlog.bat" --nolog "$rtl\uart_rx.v" "$rtl\ld14p_parser.v" "$sim\tb_ld14p_parser.v" "$sim\tb_uart_parser.v" | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'xvlog failed' }

$runs = @(
    @{ top = 'tb_ld14p_parser'; gen = 'GAP=40';      name = 'parser_gap40' },
    @{ top = 'tb_ld14p_parser'; gen = 'GAP=6';       name = 'parser_gap6'  },
    @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=0';      name = 'uart_nominal' },
    @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=25000';  name = 'uart_slow2.5pct' },
    @{ top = 'tb_uart_parser';  gen = 'BAUD_PPM=-25000'; name = 'uart_fast2.5pct' }
)

$fail = 0
foreach ($r in $runs) {
    & "$viv\xelab.bat" --nolog --debug off --generic_top $r.gen $r.top -s $r.name | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "xelab failed for $($r.name)" }
    $out = & "$viv\xsim.bat" --nolog $r.name -R 2>&1 | Out-String
    $line = ($out -split "`r?`n" | Where-Object { $_ -match '^(PASS|FAIL)' }) -join "`n"
    if (-not $line) { $line = "FAIL: no result line`n$out" }
    "{0,-18} {1}" -f $r.name, $line
    if ($line -notmatch '^PASS') { $fail++ }
}

# xvlog/xelab leave these behind in the working directory
Remove-Item -Recurse -Force xsim.dir, *.jou, *.pb, *.wdb -ErrorAction SilentlyContinue

if ($fail -gt 0) { Write-Host "$fail run(s) FAILED"; exit 1 } else { Write-Host 'ALL PASS' }
