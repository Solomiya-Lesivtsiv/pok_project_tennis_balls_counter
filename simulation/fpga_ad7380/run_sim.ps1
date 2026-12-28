# Повний прогін FPGA етапу 2 (варіант AD7380-4): тестові дані -> Icarus Verilog -> порівняння з Python.
# Потрібні: Python (numpy, matplotlib), Icarus Verilog (iverilog, vvp у PATH).
# Запуск з будь-якої папки:  powershell -File simulation/fpga_ad7380/run_sim.ps1      (+vcd: додати -Vcd для GTKWave)
param([switch]$Vcd)
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$build = Join-Path $here "build"
$env:PYTHONIOENCODING = "utf-8"

python (Join-Path $here "gen_vectors.py")
if ($LASTEXITCODE -ne 0) { exit 1 }

$rtl = Get-ChildItem (Join-Path $here "rtl\*.v") | ForEach-Object { $_.FullName }
$tb  = Get-ChildItem (Join-Path $here "tb\*.v")  | ForEach-Object { $_.FullName }
iverilog -g2005 -Wall -o (Join-Path $build "tb.vvp") -I $build -s tb_quad_top @rtl @tb
if ($LASTEXITCODE -ne 0) { exit 1 }

Push-Location $build
try {
    if ($Vcd) { vvp tb.vvp +vcd } else { vvp tb.vvp }
    if ($LASTEXITCODE -ne 0) { exit 1 }
} finally { Pop-Location }

python (Join-Path $here "check_results.py")
exit $LASTEXITCODE
