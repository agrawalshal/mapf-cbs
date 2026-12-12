"""Readers for the MovingAI MAPF benchmark formats.

Format reference: https://movingai.com/benchmarks/formats.html

Conventions used everywhere in this project
-------------------------------------------
* A cell is a (row, col) tuple.  MovingAI files store (x, y) = (col, row),
  so the readers below swap them for you.
* The grid is a list of lists of bools: grid[r][c] is True when the cell is FREE.
* Only '.' and 'G' count as free.  This matches common MAPF solver code
  (e.g. treating every other terrain character as an obstacle).
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

Cell = tuple[int, int]
Grid = list[list[bool]]

FREE_CHARS = {".", "G"}


def load_map(path: str | Path) -> Grid:
    """Read a MovingAI .map file and return a boolean free-space grid."""
    lines = Path(path).read_text().splitlines()
    if not lines or not lines[0].startswith("type"):
        raise ValueError(f"{path}: not a MovingAI map (missing 'type' line)")
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    if lines[3].strip() != "map":
        raise ValueError(f"{path}: expected 'map' on line 4")
    rows = lines[4:4 + height]
    if len(rows) != height:
        raise ValueError(f"{path}: expected {height} rows, found {len(rows)}")
    grid: Grid = []
    for r, row in enumerate(rows):
        if len(row) < width:
            raise ValueError(f"{path}: row {r} has {len(row)} chars, expected {width}")
        grid.append([ch in FREE_CHARS for ch in row[:width]])
    return grid


@dataclass(frozen=True)
class Agent:
    start: Cell
    goal: Cell
    optimal_length: float  # single-agent optimal length from the .scen file (octile!)


def load_scen(path: str | Path, k: int | None = None) -> list[Agent]:
    """Read the first k agents from a MovingAI .scen file (all agents if k is None).

    Note: the last column is the single-agent optimal length on an
    8-connected (octile) grid, so it does NOT equal the 4-connected
    shortest path we use.  It is kept only for reference.
    """
    lines = Path(path).read_text().splitlines()
    if not lines or not lines[0].startswith("version"):
        raise ValueError(f"{path}: not a MovingAI scenario (missing 'version' line)")
    agents: list[Agent] = []
    for line in lines[1:]:
        if not line.strip():
            continue
        parts = line.split("\t")
        if len(parts) < 9:
            raise ValueError(f"{path}: malformed line: {line!r}")
        sx, sy, gx, gy = (int(p) for p in parts[4:8])
        agents.append(Agent(start=(sy, sx), goal=(gy, gx), optimal_length=float(parts[8])))
        if k is not None and len(agents) == k:
            break
    if k is not None and len(agents) < k:
        raise ValueError(f"{path}: asked for {k} agents but file has only {len(agents)}")
    return agents


def neighbors(grid: Grid, cell: Cell) -> list[Cell]:
    """4-connected free neighbours of `cell` (does NOT include waiting in place)."""
    r, c = cell
    out = []
    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        nr, nc = r + dr, c + dc
        if 0 <= nr < len(grid) and 0 <= nc < len(grid[0]) and grid[nr][nc]:
            out.append((nr, nc))
    return out
