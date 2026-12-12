"""Quick ways to look at grids and solutions while debugging."""
from __future__ import annotations

from .io import Cell, Grid

_LABELS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"


def render(grid: Grid, paths: list[list[Cell]] | None = None, t: int = 0,
           goals: list[Cell] | None = None) -> str:
    """ASCII picture of the grid at time t.

    '@' obstacle, '.' free, 'A','B',... agents at time t, 'a','b',... goals.
    """
    rows = [["." if free else "@" for free in row] for row in grid]
    for i, g in enumerate(goals or []):
        rows[g[0]][g[1]] = _LABELS[i % 26].lower()
    for i, p in enumerate(paths or []):
        r, c = p[t] if t < len(p) else p[-1]
        rows[r][c] = _LABELS[i % 26]
    return "\n".join("".join(row) for row in rows)


def play(grid: Grid, paths: list[list[Cell]], goals: list[Cell] | None = None) -> None:
    """Print every timestep of a solution, one frame after another."""
    horizon = max(len(p) for p in paths)
    for t in range(horizon):
        print(f"t = {t}")
        print(render(grid, paths, t, goals))
        print()
