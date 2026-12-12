# joint space A* baseline - optimal but only works for like 3-4 robots
# state = all robots' positions + a "finished" flag for each robot
# finished robot stays on its goal forever and costs nothing more
# each step: unfinished robots move or wait (cost 1 each), a robot on its goal can
# also choose to finish (cost 0). up to 5^k successors per state, that's why it blows up
# heuristic = sum of BFS distances of unfinished robots (admissible, ignores other robots)
# mainly used to check that CBS gives the optimal cost on small cases
import heapq
import itertools
import time

from mapf.io import neighbors
from solvers.space_time_astar import bfs_distances


def solve(grid, starts, goals, deadline):
    k = len(starts)
    stats = {"expanded": 0, "generated": 1}
    hs = [bfs_distances(grid, g) for g in goals]
    if any(s not in h for s, h in zip(starts, hs)):
        return None, stats

    def h_of(pos, done):
        return sum(hs[i][pos[i]] for i in range(k) if not done[i])

    start = (tuple(starts), (False,) * k)
    g_best = {start: 0}
    parent = {start: None}
    counter = itertools.count()
    open_list = [(h_of(*start), next(counter), start)]
    closed = set()

    while open_list:
        if time.perf_counter() > deadline:
            return None, stats
        _, _, state = heapq.heappop(open_list)
        if state in closed:
            continue
        closed.add(state)
        stats["expanded"] += 1
        pos, done = state
        if all(done):
            return _paths_from(parent, state, k), stats

        # options for each robot: (new cell, finished?, cost)
        options = []
        for i in range(k):
            if done[i]:
                options.append([(pos[i], True, 0)])
                continue
            o = [(n, False, 1) for n in neighbors(grid, pos[i]) + [pos[i]]]
            if pos[i] == goals[i]:
                o.append((pos[i], True, 0))
            options.append(o)

        g = g_best[state]
        # every combination of moves -> this is the 5^k part
        for combo in itertools.product(*options):
            new_pos = tuple(c[0] for c in combo)
            if len(set(new_pos)) < k:   # two robots in the same cell
                continue
            if any(new_pos[i] == pos[j] and new_pos[j] == pos[i] and pos[i] != pos[j]
                   for i in range(k) for j in range(i + 1, k)):   # swap
                continue
            nxt = (new_pos, tuple(c[1] for c in combo))
            ng = g + sum(c[2] for c in combo)
            if ng < g_best.get(nxt, float("inf")):
                g_best[nxt] = ng
                parent[nxt] = state
                heapq.heappush(open_list, (ng + h_of(*nxt), next(counter), nxt))
                stats["generated"] += 1
    return None, stats


def _paths_from(parent, state, k):
    # walk back through parents and split into one path per robot
    seq = []
    while state is not None:
        seq.append(state)
        state = parent[state]
    seq.reverse()
    paths = []
    for i in range(k):
        p = []
        for pos, done in seq:
            p.append(pos[i])
            if done[i]:
                break
        # waiting at the goal at the end is free, so cut it off
        while len(p) > 1 and p[-1] == p[-2]:
            p.pop()
        paths.append(p)
    return paths