"""Run solvers on MovingAI benchmark instances and log results to CSV.

Example (after downloading the benchmark, see README):
    python run_experiments.py --maps random-32-32-20 room-32-32-4 \
        --solvers solvers.cbs:solve --ks 2 4 6 8 10 --scens 1-25 --time-limit 60

For each (map, scenario, solver) the number of agents is increased through
--ks; once a solver fails at some k it is not run for larger k on that
scenario (the standard "add agents until it breaks" protocol).
Every returned solution is checked by mapf.validate before it is logged.
"""
from __future__ import annotations

import argparse
import csv
import importlib
import json
import time
from pathlib import Path

from mapf.io import load_map, load_scen
from mapf.validate import assert_valid, sum_of_costs


def find_file(folder: str, name: str) -> Path:
    """Find `name` in `folder` or any sub-folder (zips sometimes unpack one level deeper)."""
    direct = Path(folder) / name
    if direct.exists():
        return direct
    hits = list(Path(folder).rglob(name))
    if not hits:
        raise FileNotFoundError(f"{name} not found under {folder}")
    return hits[0]


def load_solver(spec: str):
    module, func = spec.split(":")
    return getattr(importlib.import_module(module), func)


def parse_range(text: str) -> list[int]:
    out: list[int] = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--map-dir", default="data/mapf-map")
    ap.add_argument("--scen-dir", default="data/scen-random")
    ap.add_argument("--scen-type", default="random", help="random or even")
    ap.add_argument("--maps", nargs="+", required=True, help="map names without .map")
    ap.add_argument("--solvers", nargs="+", required=True, help="module:function, e.g. solvers.cbs:solve")
    ap.add_argument("--ks", nargs="+", type=int, required=True)
    ap.add_argument("--scens", default="1-25", help="e.g. 1-25 or 1,3,5")
    ap.add_argument("--time-limit", type=float, default=60.0)
    ap.add_argument("--out", default="results.csv")
    args = ap.parse_args()

    out_path = Path(args.out)
    new_file = not out_path.exists()
    fields = ["map", "scen", "k", "solver", "success", "runtime_s", "soc", "stats"]
    with out_path.open("a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        if new_file:
            writer.writeheader()
        for map_name in args.maps:
            grid = load_map(find_file(args.map_dir, f"{map_name}.map"))
            for scen_id in parse_range(args.scens):
                scen_file = find_file(args.scen_dir, f"{map_name}-{args.scen_type}-{scen_id}.scen")
                all_agents = load_scen(scen_file)
                for spec in args.solvers:
                    solve = load_solver(spec)
                    for k in sorted(args.ks):
                        if k > len(all_agents):
                            break
                        agents = all_agents[:k]
                        starts = [a.start for a in agents]
                        goals = [a.goal for a in agents]
                        t0 = time.perf_counter()
                        paths, stats = solve(grid, starts, goals, t0 + args.time_limit)
                        runtime = time.perf_counter() - t0
                        ok = paths is not None
                        if ok:
                            assert_valid(grid, starts, goals, paths)
                        writer.writerow({
                            "map": map_name, "scen": scen_id, "k": k, "solver": spec,
                            "success": int(ok), "runtime_s": f"{runtime:.4f}",
                            "soc": sum_of_costs(paths) if ok else "",
                            "stats": json.dumps(stats),
                        })
                        f.flush()
                        print(f"{map_name} scen {scen_id} k={k} {spec}: "
                              f"{'ok' if ok else 'FAIL'} {runtime:.2f}s")
                        if not ok:
                            break


if __name__ == "__main__":
    main()