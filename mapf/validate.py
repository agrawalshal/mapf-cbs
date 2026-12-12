"""Independent checker for MAPF solutions.

Keep this file SEPARATE from your solver code and never reuse your solver's
conflict detection here: the point is a second, independent implementation
that catches bugs in the first one.

Path convention
---------------
paths[i] is a list of cells; paths[i][t] is agent i's position at time t.
After its last entry an agent stays at its goal forever.  So an agent that
finished early can still be hit by another agent walking through its goal.

Cost convention (sum of costs, SOC)
-----------------------------------
cost(path) = time at which the agent reaches its goal and never leaves again.
Trailing "waits at the goal" are therefore free.
"""
from __future__ import annotations

from .io import Cell, Grid


def path_cost(path: list[Cell]) -> int:
    t = len(path) - 1
    while t > 0 and path[t - 1] == path[-1]:
        t -= 1
    return t


def sum_of_costs(paths: list[list[Cell]]) -> int:
    return sum(path_cost(p) for p in paths)


def _at(path: list[Cell], t: int) -> Cell:
    return path[t] if t < len(path) else path[-1]


def find_violations(grid: Grid, starts: list[Cell], goals: list[Cell],
                    paths: list[list[Cell]]) -> list[str]:
    """Return a list of human-readable problems; empty list means the solution is valid."""
    problems: list[str] = []
    if len(paths) != len(starts):
        return [f"expected {len(starts)} paths, got {len(paths)}"]

    h, w = len(grid), len(grid[0])
    for i, p in enumerate(paths):
        if not p:
            problems.append(f"agent {i}: empty path")
            continue
        if p[0] != starts[i]:
            problems.append(f"agent {i}: starts at {p[0]}, expected {starts[i]}")
        if p[-1] != goals[i]:
            problems.append(f"agent {i}: ends at {p[-1]}, expected {goals[i]}")
        for t, (r, c) in enumerate(p):
            if not (0 <= r < h and 0 <= c < w) or not grid[r][c]:
                problems.append(f"agent {i}: blocked/out-of-bounds cell {(r, c)} at t={t}")
        for t in range(len(p) - 1):
            (r1, c1), (r2, c2) = p[t], p[t + 1]
            if abs(r1 - r2) + abs(c1 - c2) > 1:
                problems.append(f"agent {i}: illegal jump {p[t]} -> {p[t + 1]} at t={t}")
    if problems:
        return problems

    horizon = max(len(p) for p in paths)
    for t in range(horizon):
        seen: dict[Cell, int] = {}
        for i, p in enumerate(paths):
            cell = _at(p, t)
            if cell in seen:
                problems.append(f"vertex conflict: agents {seen[cell]} and {i} at {cell}, t={t}")
            else:
                seen[cell] = i
        if t + 1 < horizon:
            for i in range(len(paths)):
                for j in range(i + 1, len(paths)):
                    a0, a1 = _at(paths[i], t), _at(paths[i], t + 1)
                    b0, b1 = _at(paths[j], t), _at(paths[j], t + 1)
                    if a0 == b1 and a1 == b0 and a0 != a1:
                        problems.append(
                            f"edge conflict: agents {i} and {j} swap {a0}<->{a1}, t={t}->{t + 1}")
    return problems


def assert_valid(grid, starts, goals, paths) -> None:
    problems = find_violations(grid, starts, goals, paths)
    if problems:
        raise AssertionError("invalid MAPF solution:\n  " + "\n  ".join(problems[:20]))
