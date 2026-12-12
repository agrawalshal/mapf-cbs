# prioritized planning baseline (Erdmann & Lozano-Perez 1987, Silver 2005)
# plan robots one at a time in order 0,1,2,... earlier robots = moving obstacles
# fast but not optimal, and not complete (bad order -> can fail even if a solution exists)
import time

from solvers.space_time_astar import bfs_distances, space_time_astar


def solve(grid, starts, goals, deadline):
    stats = {"low_level_calls": 0, "low_level_expanded": 0}
    n_free = sum(row.count(True) for row in grid)
    vertex = set()
    edge = set()
    paths = []

    for i in range(len(starts)):
        if time.perf_counter() > deadline:
            return None, stats

        # robots already planned stay on their goal forever after arriving,
        # so block their goal cells from arrival time onwards.
        # bug I had: at first I only reserved the cells up to the end of each path,
        # so later robots walked right through parked robots. validator caught it.
        # (also storing it as cell -> time instead of one constraint per step made it way faster on Boston)
        parked = {p[-1]: len(p) - 1 for p in paths}
        horizon = max([len(p) for p in paths] + [0]) + n_free

        stats["low_level_calls"] += 1
        h = bfs_distances(grid, goals[i])
        p = space_time_astar(grid, starts[i], goals[i], vertex, edge, h,
                             max_time=horizon, stats=stats, parked=parked, deadline=deadline)
        if p is None:   # this is the incomplete case, no backtracking
            return None, stats
        paths.append(p)

        # reserve this path for everyone after
        for t, cell in enumerate(p):
            vertex.add((cell, t))
        for t in range(len(p) - 1):
            if p[t] != p[t + 1]:
                edge.add((p[t + 1], p[t], t))   # block the head-on swap
    return paths, stats