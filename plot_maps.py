"""Pictures of the benchmark maps, optionally with a solved instance drawn on top.

    python plot_maps.py                       # the five project maps, no robots
    python plot_maps.py --solve 10            # + CBS paths for the first 10 robots of scenario 1
    python plot_maps.py --solve 20 --solver solvers.prioritized:solve --scen 3

Writes, in the maps/ folder:
    <map>.png       one picture per map
    all_maps.png    the five maps side by side (good for the poster / paper)
"""
from __future__ import annotations

import argparse
import importlib
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe

from mapf.io import load_map, load_scen
from mapf.validate import assert_valid, sum_of_costs
from run_experiments import find_file

MAPS = ["random-32-32-20", "room-32-32-4", "maze-32-32-2",
        "warehouse-10-20-10-2-1", "Boston_0_256"]
LABELS = {"random-32-32-20": "random", "room-32-32-4": "room", "maze-32-32-2": "maze",
          "warehouse-10-20-10-2-1": "warehouse", "Boston_0_256": "city (Boston)"}
COLORS = plt.get_cmap("tab20").colors


def draw(ax, grid, title, starts=None, goals=None, paths=None) -> None:
    h, w = len(grid), len(grid[0])
    ax.imshow([[0.0 if not f else 1.0 for f in row] for row in grid],
              cmap="gray", vmin=0, vmax=1, interpolation="nearest")
    if max(h, w) <= 40:                                   # cell grid only where it is readable
        ax.set_xticks([x - 0.5 for x in range(w + 1)], minor=True)
        ax.set_yticks([y - 0.5 for y in range(h + 1)], minor=True)
        ax.grid(which="minor", color="0.85", linewidth=0.3)
    ax.tick_params(which="both", length=0, labelbottom=False, labelleft=False)
    lw = 3.0 if max(h, w) <= 40 else 2.0
    ms = 40 if max(h, w) <= 40 else 20
    for i, p in enumerate(paths or []):
        col = COLORS[i % len(COLORS)]
        ax.plot([c for _, c in p], [r for r, _ in p], color=col, linewidth=lw, alpha=1.0,
                path_effects=[pe.Stroke(linewidth=lw + 1.5, foreground="black"), pe.Normal()])
        ax.scatter(starts[i][1], starts[i][0], s=ms, color=col, edgecolors="black", linewidths=0.3, zorder=3)
        ax.scatter(goals[i][1], goals[i][0], s=ms * 2, marker="*", color=col,
                   edgecolors="black", linewidths=0.3, zorder=3)
    ax.set_title(title, fontsize=10)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--map-dir", default="data/mapf-map")
    ap.add_argument("--scen-dir", default="data/scen-random")
    ap.add_argument("--maps", nargs="+", default=MAPS)
    ap.add_argument("--solve", type=int, default=0, help="number of robots to solve and draw (0 = map only)")
    ap.add_argument("--solver", default="solvers.cbs:solve")
    ap.add_argument("--scen", type=int, default=1)
    ap.add_argument("--time-limit", type=float, default=60)
    ap.add_argument("--out", default="maps")
    a = ap.parse_args()

    out = Path(a.out)
    out.mkdir(exist_ok=True)
    module, func = a.solver.split(":")
    solve = getattr(importlib.import_module(module), func)

    panels = []
    for m in a.maps:
        grid = load_map(find_file(a.map_dir, f"{m}.map"))
        h, w = len(grid), len(grid[0])
        free = sum(row.count(True) for row in grid)
        title = f"{LABELS.get(m, m)}  ({w}x{h}, {free} free cells)"
        starts = goals = paths = None
        if a.solve:
            agents = load_scen(find_file(a.scen_dir, f"{m}-random-{a.scen}.scen"), a.solve)
            starts, goals = [x.start for x in agents], [x.goal for x in agents]
            t0 = time.perf_counter()
            paths, _ = solve(grid, starts, goals, t0 + a.time_limit)
            dt = time.perf_counter() - t0
            if paths is None:
                print(f"{m}: {func} found no solution for {a.solve} robots within {a.time_limit:.0f}s; drawing the map only")
                starts = goals = None
            else:
                assert_valid(grid, starts, goals, paths)
                title += f"\n{a.solve} robots, SOC {sum_of_costs(paths)}, {dt:.2f}s"
                print(f"{m}: solved {a.solve} robots, SOC {sum_of_costs(paths)}, {dt:.2f}s")
        panels.append((grid, title, starts, goals, paths))

        fig, ax = plt.subplots(figsize=(5, 5 * h / w + 0.4))
        draw(ax, grid, title, starts, goals, paths)
        fig.tight_layout()
        fig.savefig(out / f"{m}.png", dpi=200)
        plt.close(fig)
        print(f"saved {out / (m + '.png')}")

    fig, axes = plt.subplots(1, len(panels), figsize=(3.6 * len(panels), 4.2), squeeze=False)
    for ax, panel in zip(axes[0], panels):
        draw(ax, *panel)
    fig.tight_layout()
    fig.savefig(out / "all_maps.png", dpi=200)
    plt.close(fig)
    print(f"saved {out / 'all_maps.png'}")


if __name__ == "__main__":
    main()