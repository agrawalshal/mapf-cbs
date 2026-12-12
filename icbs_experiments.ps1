# ICBS runs - same maps, scenarios, k values and 60 s limit as plain CBS
# run from the mapf-cbs folder with the venv on:   .\icbs_experiments.ps1
# each map goes to results\icbs\<map>.csv. maps that already have a file get skipped,
# so if it stops halfway just run it again. takes a few hours.

$T = 60
$S = "1-25"
$plan = [ordered]@{
  "random-32-32-20"        = "5 10 15 20 25 30 35 40 50 60"
  "room-32-32-4"           = "5 10 15 20 25 30 35 40 50"
  "maze-32-32-2"           = "2 4 6 8 10 12 15 20 25"
  "warehouse-10-20-10-2-1" = "10 20 30 40 50 60 80 100"
  "Boston_0_256"           = "10 20 30 40 50 60 80 100"
}

New-Item -ItemType Directory -Force results\icbs | Out-Null
foreach ($m in $plan.Keys) {
  $out = "results\icbs\$m.csv"
  if (Test-Path $out) { Write-Host "skipping $m ($out exists)"; continue }
  # write to a .partial file first so a crashed run doesn't look finished
  $tmp = "results\icbs\$m.partial.csv"
  if (Test-Path $tmp) { Remove-Item $tmp }
  $start = Get-Date
  Write-Host "=== $m  (started $start)"
  $ks = $plan[$m].Split(" ")
  python run_experiments.py --maps $m --solvers solvers.icbs:solve --ks $ks --scens $S --time-limit $T --out $tmp
  Move-Item $tmp $out
  Write-Host "=== $m done in $((Get-Date) - $start)"
}

# redo the plots and summary with everything
$files = Get-ChildItem results\*.csv, results\ecbs\*.csv, results\icbs\*.csv | Where-Object { $_.Name -notlike "*.partial.csv" } | ForEach-Object { $_.FullName }
python plot_results.py $files
python analyze_results.py $files