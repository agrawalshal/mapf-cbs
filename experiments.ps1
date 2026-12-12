# Full Tier 1 experiment run (Windows PowerShell).
# Run from the mapf-cbs folder with the venv active:   .\experiments.ps1
#
# Each map writes its own file, results\<map>.csv. A map whose file already
# exists is SKIPPED, so if the run stops, just start it again and it carries on
# with the next unfinished map. To redo a map, delete its file first.
# Expect roughly 5-6 hours in total; keep the laptop plugged in and awake.

$T = 60          # time limit per run, seconds
$S = "1-25"      # all 25 random scenarios

# Map name -> agent counts to try. Each solver stops increasing k on a
# scenario after its first failure, so generous lists cost little.
$plan = [ordered]@{
  "random-32-32-20"        = "5 10 15 20 25 30 35 40 50 60"
  "room-32-32-4"           = "5 10 15 20 25 30 35 40 50"
  "maze-32-32-2"           = "2 4 6 8 10 12 15 20 25"
  "warehouse-10-20-10-2-1" = "10 20 30 40 50 60 80 100"
  "Boston_0_256"           = "10 20 30 40 50 60 80 100"
}
# joint-space A* is only feasible for a few agents; run it on the small maps
$jointMaps = @("random-32-32-20", "room-32-32-4", "maze-32-32-2")

New-Item -ItemType Directory -Force results | Out-Null
foreach ($m in $plan.Keys) {
  $out = "results\$m.csv"
  if (Test-Path $out) { Write-Host "skipping $m ($out exists)"; continue }
  $tmp = "results\$m.partial.csv"
  if (Test-Path $tmp) { Remove-Item $tmp }
  $start = Get-Date
  Write-Host "=== $m  (started $start)"
  $ks = $plan[$m].Split(" ")
  python run_experiments.py --maps $m --solvers solvers.cbs:solve solvers.prioritized:solve --ks $ks --scens $S --time-limit $T --out $tmp
  if ($jointMaps -contains $m) {
    python run_experiments.py --maps $m --solvers solvers.joint_astar:solve --ks 2 3 4 --scens $S --time-limit $T --out $tmp
  }
  Move-Item $tmp $out
  Write-Host "=== $m done in $((Get-Date) - $start)"
}

python plot_results.py (Get-ChildItem results\*.csv | Where-Object { $_.Name -notlike "*.partial.csv" } | ForEach-Object { $_.FullName })