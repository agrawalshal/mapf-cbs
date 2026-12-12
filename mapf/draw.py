"""Pictures of MAPF solutions: a static path plot and an animated GIF.

    python -m mapf.draw data/toy/room8.map data/toy/room8_example_solution.json
writes  <solution>.png  (all paths) and  <solution>.gif  (robots moving).

The solution JSON is {"starts": [[r,c],...], "goals": [[r,c],...],
"paths": [[[r,c],[r,c],...], ...]}  -- use save_solution() to write one
from your own solver's output.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from .io import Cell, Grid, load_map
from .validate import path_cost, sum_of_costs

COLORS = plt.get_cmap("tab10").colors


def save_solution(path: str | Path, starts, goals, paths) -> None:
    Path(path).write_text(json.dumps({"starts": starts, "goals": goals, "paths": paths}))


def load_solution(path: str | Path):
    d = json.loads(Path(path).read_text())
    as_cells = lambda xs: [tuple(x) for x in xs]
    return as_cells(d["starts"]), as_cells(d["goals"]), [as_cells(p) for p in d["paths"]]


def _base(ax, grid: Grid) -> None:
    h, w = len(grid), len(grid[0])
    img = [[0.15 if not free else 1.0 for free in row] for row in grid]
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="upper")
    ax.set_xticks([x - 0.5 for x in range(w + 1)], minor=True)
    ax.set_yticks([y - 0.5 for y in range(h + 1)], minor=True)
    ax.grid(which="minor", color="0.8", linewidth=0.5)
    ax.tick_params(which="both", length=0, labelbottom=False, labelleft=False)


def _goal_markers(ax, goals: list[Cell]) -> None:
    for i, (r, c) in enumerate(goals):
        ax.scatter(c, r, marker="*", s=260, color=COLORS[i % 10],
                   edgecolors="black", linewidths=0.6, zorder=3)


def draw_paths(grid: Grid, starts, goals, paths, out: str | Path, title: str = "") -> None:
    fig, ax = plt.subplots(figsize=(5, 5))
    _base(ax, grid)
    k = len(paths)
    for i, p in enumerate(paths):
        # small per-agent offset so overlapping routes stay visible
        off = (i - (k - 1) / 2) * 0.08
        xs = [c + off for _, c in p]
        ys = [r + off for r, _ in p]
        ax.plot(xs, ys, color=COLORS[i % 10], linewidth=2.2, alpha=0.9, zorder=2,
                label=f"agent {i} (cost {path_cost(p)})")
        ax.scatter(starts[i][1], starts[i][0], s=520, facecolors="none",
                   edgecolors=COLORS[i % 10], linewidths=2.5, zorder=4)
        waits = [p[t] for t in range(1, len(p)) if p[t] == p[t - 1] and p[t] != p[-1]]
        if waits:
            ax.scatter([c + off for _, c in waits], [r + off for r, _ in waits], s=70,
                       marker="x", color=COLORS[i % 10], linewidths=2.2, zorder=4)
    _goal_markers(ax, goals)
    ax.set_title(title or f"SOC = {sum_of_costs(paths)}   (ring = start, ★ = goal, × = wait)", fontsize=10)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=2, fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def animate(grid: Grid, goals, paths, out: str | Path, fps: int = 3) -> None:
    horizon = max(len(p) for p in paths)
    fig, ax = plt.subplots(figsize=(4.5, 4.8))
    _base(ax, grid)
    _goal_markers(ax, goals)
    dots = [ax.scatter([], [], s=260, color=COLORS[i % 10], edgecolors="black", zorder=5)
            for i in range(len(paths))]
    labels = [ax.text(0, 0, str(i), ha="center", va="center", fontsize=8,
                      color="white", weight="bold", zorder=6) for i in range(len(paths))]
    title = ax.set_title("")

    def frame(t):
        for i, p in enumerate(paths):
            r, c = p[t] if t < len(p) else p[-1]
            dots[i].set_offsets([[c, r]])
            labels[i].set_position((c, r))
        title.set_text(f"t = {t}")
        return dots + labels + [title]

    anim = FuncAnimation(fig, frame, frames=horizon + 2, interval=1000 // fps)
    anim.save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: python -m mapf.draw <map file> <solution.json>")
    grid = load_map(sys.argv[1])
    starts, goals, paths = load_solution(sys.argv[2])
    stem = Path(sys.argv[2]).with_suffix("")
    draw_paths(grid, starts, goals, paths, f"{stem}.png")
    animate(grid, goals, paths, f"{stem}.gif")
    print(f"wrote {stem}.png and {stem}.gif")
