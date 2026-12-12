# Tier 2: ECBS with four suboptimality weights (Windows PowerShell).
# Run from the mapf-cbs folder with the venv active:   .\ecbs_experiments.ps1
#
# Writes results\ecbs\<map>.csv. A map whose file already exists is SKIPPED, so
# you can stop and restart, or run a few maps per night. To redo a map, delete
# its file first. Prioritized planning is re-run on the same (larger) agent
# counts so the two can be compared at every k ECBS reaches.
# Expect roughly 8-10 hours for all five maps: about 1-1.5 h for each 32x32 map,
# 2.5-3.5 h each for warehouse and Boston. Two nights is fine (it resumes).

$T = 60
$S = "1-25"
$ecbs = @("solvers.ecbs:solve_w1_01", "solvers.ecbs:solve_w1_05",
          "solvers.ecbs:solve_w1_1",  "solvers.ecbs:solve_w1_5")

$plan = [ordered]@{
  "random-32-32-20"        = "10 20 30 40 50 60 70 80 100 120"
  "room-32-32-4"           = "10 15 20 25 30 40 50 60 80"
  "maze-32-32-2"           = "5 10 15 20 25 30 40 50"
  "warehouse-10-20-10-2-1" = "20 40 60 80 100 150"
  "Boston_0_256"           = "20 40 60 80 100 150"
}

New-Item -ItemType Directory -Force results\ecbs | Out-Null
foreach ($m in $plan.Keys) {
  $out = "results\ecbs\$m.csv"
  if (Test-Path $out) { Write-Host "skipping $m ($out exists)"; continue }
  $tmp = "results\ecbs\$m.partial.csv"
  if (Test-Path $tmp) { Remove-Item $tmp }
  $start = Get-Date
  Write-Host "=== $m  (started $start)"
  $ks = $plan[$m].Split(" ")
  python run_experiments.py --maps $m --solvers $ecbs solvers.prioritized:solve --ks $ks --scens $S --time-limit $T --out $tmp
  Move-Item $tmp $out
  Write-Host "=== $m done in $((Get-Date) - $start)"
}

$files = Get-ChildItem results\*.csv, results\ecbs\*.csv | Where-Object { $_.Name -notlike "*.partial.csv" } | ForEach-Object { $_.FullName }
python plot_results.py $files
python analyze_results.py $files