"""Visualize space-time A* for one robot: prints the path, saves a PNG and a GIF.

Examples (run from the mapf-cbs folder):
    python demo_astar.py                                   # 3 built-in demos
    python demo_astar.py --map data/toy/room8.map --start 0 0 --goal 7 7
    python demo_astar.py --map data/toy/pocket.map --start 0 0 --goal 0 2 --vertex 0 1 1
    python demo_astar.py --map data/toy/pocket.map --start 0 0 --goal 0 2 --edge 0 0 0 1 0

Cells are (row, col).
  --vertex R C T        robot may not be at (R, C) at time T          (repeatable)
  --edge R1 C1 R2 C2 T  robot may not move (R1,C1)->(R2,C2) from T to T+1 (repeatable)
Output goes to the demo_output/ folder.
"""
from __future__ import annotations

import argparse
from pathlib import Path

from mapf.draw import animate, draw_paths
from mapf.io import load_map
from mapf.validate import path_cost
from solvers.space_time_astar import bfs_distances, space_time_astar

OUT = Path("demo_output")

DEMOS = [
    # name, map, start, goal, vertex constraints, edge constraints
    ("room8_free", "data/toy/room8.map", (0, 0), (7, 7), set(), set()),
    ("pocket_wait", "data/toy/pocket.map", (0, 0), (0, 2), {((0, 1), 1)}, set()),
    ("pocket_goal_blocked", "data/toy/pocket.map", (0, 0), (0, 2), {((0, 2), 4)}, set()),
]


def run(name, map_file, start, goal, vc, ec) -> None:
    grid = load_map(map_file)
    h = bfs_distances(grid, goal)
    path = space_time_astar(grid, start, goal, vc, ec, h)
    print(f"\n== {name}")
    print(f"   vertex constraints: {sorted(vc) or 'none'}")
    print(f"   edge constraints:   {sorted(ec) or 'none'}")
    if path is None:
        print("   no path found")
        return
    print(f"   cost {path_cost(path)}")
    for t, cell in enumerate(path):
        note = "  (wait)" if t > 0 and cell == path[t - 1] else ""
        print(f"   t={t}: {cell}{note}")
    OUT.mkdir(exist_ok=True)
    title = f"{name}: cost {path_cost(path)}"
    draw_paths(grid, [start], [goal], [path], OUT / f"{name}.png", title)
    animate(grid, [goal], [path], OUT / f"{name}.gif")
    print(f"   saved {OUT / name}.png and .gif")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map")
    ap.add_argument("--start", nargs=2, type=int)
    ap.add_argument("--goal", nargs=2, type=int)
    ap.add_argument("--vertex", nargs=3, type=int, action="append", default=[])
    ap.add_argument("--edge", nargs=5, type=int, action="append", default=[])
    ap.add_argument("--name", default="custom")
    a = ap.parse_args()

    if a.map is None:
        for demo in DEMOS:
            run(*demo)
        return
    if a.start is None or a.goal is None:
        ap.error("--map needs --start and --goal")
    vc = {((r, c), t) for r, c, t in a.vertex}
    ec = {((r1, c1), (r2, c2), t) for r1, c1, r2, c2, t in a.edge}
    run(a.name, a.map, tuple(a.start), tuple(a.goal), vc, ec)


if __name__ == "__main__":
    main()
