# Multi-Agent Path Finding with Conflict-Based Search

Plans collision-free paths for many robots on a grid, minimizing the sum of costs (SOC).
I implemented CBS and two variants (ECBS, ICBS), compared them with prioritized planning
and joint-space A*, and ran everything on 5 maps from the MovingAI MAPF benchmark.
The report has the full write-up, pseudocode and results.

## Files

| File | What it is |
|---|---|
| `solvers/space_time_astar.py` | BFS heuristic + space-time A* for one robot (low level) |
| `solvers/cbs.py` | Conflict-Based Search, optimal |
| `solvers/icbs.py` | CBS that splits cardinal conflicts first, using MDDs (the conflict prioritization part of ICBS) |
| `solvers/ecbs.py` | ECBS, bounded suboptimal (cost <= w * optimal), focal search at both levels |
| `solvers/prioritized.py` | Prioritized planning baseline (fast, not optimal or complete) |
| `solvers/joint_astar.py` | Joint-space A* baseline (optimal, only ~4 robots) |
| `mapf/io.py` | reads MovingAI `.map` / `.scen` files |
| `mapf/validate.py` | independent solution checker (vertex/swap conflicts, parked robots, illegal moves) + SOC |
| `mapf/draw.py`, `mapf/visualize.py` | PNG / GIF of solutions |
| `run_experiments.py` | runs solvers over maps x scenarios x k, validates every solution, writes a CSV |
| `experiments.ps1`, `ecbs_experiments.ps1`, `icbs_experiments.ps1` | the full experiment runs |
| `plot_results.py` | success rate, runtime and CT-node plots |
| `analyze_results.py` | numbers used in the report (correctness checks, 50% points, suboptimality, ICBS vs CBS, Spearman) |
| `results/` | raw CSVs from my runs |
| `tests/` | 29 tests on small toy maps with known optimal costs |

## Setup (Windows PowerShell)

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python -m pytest -q tests          # should say 29 passed
```

Benchmark maps aren't in the repo, download them once:

```powershell
curl.exe -L -o data\mapf-map.zip https://movingai.com/benchmarks/mapf/mapf-map.zip
curl.exe -L -o data\mapf-scen-random.zip https://movingai.com/benchmarks/mapf/mapf-scen-random.zip
Expand-Archive data\mapf-map.zip -DestinationPath data\mapf-map
Expand-Archive data\mapf-scen-random.zip -DestinationPath data\scen-random
```

## Running

Quick test on one map (a few minutes):

```powershell
python run_experiments.py --maps random-32-32-20 --solvers solvers.cbs:solve solvers.icbs:solve --ks 5 10 15 20 --scens 1-5 --time-limit 30 --out quick.csv
python plot_results.py quick.csv --prefix quick_
```

Full runs (several hours each, they skip maps that are already done so you can restart them):

```powershell
.\experiments.ps1          # CBS, prioritized, joint A*
.\ecbs_experiments.ps1     # ECBS, w = 1.01, 1.05, 1.1, 1.5
.\icbs_experiments.ps1     # ICBS
```

Plots + summary numbers from all results:

```powershell
$files = Get-ChildItem results\*.csv, results\ecbs\*.csv, results\icbs\*.csv | ForEach-Object { $_.FullName }
python plot_results.py $files
python analyze_results.py $files
```

## Conventions

* cells are `(row, col)`, MovingAI files use `(x, y)` so `io.py` swaps them
* `paths[i][t]` = robot i at time t, after its path ends it stays on its goal forever
* path cost = last time it arrives at its goal (waiting at the goal after that is free), SOC = sum over robots
* every solver has the same interface: `solve(grid, starts, goals, deadline) -> (paths or None, stats)`
* the `.scen` files list 8-connected optimal lengths, my grid is 4-connected so those numbers won't match

## Main results (60 s limit, 25 scenarios per map)

| | random | room | maze | warehouse | Boston |
|---|---|---|---|---|---|
| CBS 50% point (agents) | 23 | 18 | 12 | 29 | 26 |
| ICBS | 33 | 22 | 15 | 38 | 28 |
| ECBS w=1.5 | >120 | >80 | >50 | 133 | 124 |
| Prioritized | >120 | 46 | 29 | >150 | >150 |

* CBS matched joint A* on all 198 instances both solved, ICBS matched CBS on all 431
* ECBS with w=1.5 stayed within ~1% of optimal on average
* prioritized planning was up to 26% above optimal and failed outright (incomplete) 55 times

## Notes

Written from scratch in Python, no MAPF libraries. I used Claude for help
with parts of the code debugging; the experiments, results and analysis are mine.