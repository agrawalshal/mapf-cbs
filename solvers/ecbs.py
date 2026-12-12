# ECBS - bounded suboptimal CBS (Barer et al. 2014)
# same two levels as CBS but both use FOCAL search with weight w >= 1
#   low level: focal A*. OPEN sorted by f, FOCAL = nodes with f <= w * f_min,
#              sorted by # of conflicts with the other robots' paths
#              f_min at the end = lower bound (LB) on this robot's optimal cost
#   high level: OPEN sorted by LB (sum of robots' LBs), FOCAL = nodes with
#               cost <= w * LB_min, sorted by # of conflicts
# LB_min <= optimal SOC so the answer is always <= w * optimal
# w = 1 -> same as CBS
# solve_w1_01 etc at the bottom are just for run_experiments.py
import heapq
import itertools
import time
from collections import defaultdict

from mapf.validate import path_cost
from solvers.cbs import Constraints, _constraint_for, count_conflicts, first_conflict
from solvers.space_time_astar import bfs_distances, neighbor_table


# ---------- conflict table ----------
# keeps track of where the OTHER robots are so focal A* can count conflicts fast
class ConflictTable:

    def __init__(self, paths, skip):
        self.at = defaultdict(int)        # (cell, t) -> how many robots there
        self.moves = defaultdict(int)     # (from, to, t) -> how many robots doing that move
        self.parked = defaultdict(list)   # cell -> times when a robot parks there for good
        self.visits = defaultdict(list)   # cell -> times other robots pass through (for our goal)
        for j, p in enumerate(paths):
            if j == skip or p is None:
                continue
            for t, c in enumerate(p):
                self.at[(c, t)] += 1
                self.visits[c].append(t)
            for t in range(len(p) - 1):
                if p[t] != p[t + 1]:
                    self.moves[(p[t], p[t + 1], t)] += 1
            self.parked[p[-1]].append(len(p) - 1)

    def step(self, cell, nxt, t):
        # conflicts from moving cell -> nxt between t and t+1
        n = self.at.get((nxt, t + 1), 0)
        for since in self.parked.get(nxt, ()):
            if t + 1 > since:   # robot parked there (its arrival step is already in `at`)
                n += 1
        if cell != nxt:
            n += self.moves.get((nxt, cell, t), 0)   # swap
        return n

    def after_arrival(self, goal, t):
        # robots that drive through our goal after we park on it at time t
        return sum(1 for s in self.visits.get(goal, ()) if s > t)


# ---------- low level ----------
def focal_astar(grid, start, goal, cons, h, table, w, deadline, stats):
    # returns (path, lower bound) or (None, None)
    if start not in h:
        return None, None
    moves = neighbor_table(grid)
    # same time bound and goal rule as space time A*
    latest = max([t for _, t in cons.vertex] + [t for *_, t in cons.edge] + [0])
    max_time = latest + len(moves) + 1
    goal_blocked_until = max([t for c, t in cons.vertex if c == goal] + [-1])

    tick = itertools.count()
    # open_heap entries: (f, tie, cell, t, conflicts), only used to know f_min
    open_heap = [(h[start], next(tick), start, 0, 0)]
    pending = []    # in OPEN but f too big for FOCAL right now
    focal = [(0, h[start], 0, next(tick), start, 0)]   # (conflicts, f, -g, tie, cell, t)
    best_c = {(start, 0): 0}
    parent = {(start, 0): None}
    closed = set()
    f_min = h[start]
    expanded = 0

    def push(cell, t, c):
        f = t + h[cell]
        e = next(tick)
        heapq.heappush(open_heap, (f, e, cell, t, c))
        if f <= w * f_min:
            heapq.heappush(focal, (c, f, -t, e, cell, t))
        else:
            heapq.heappush(pending, (f, e, cell, t, c))

    def stale(entry_cell, entry_t, entry_c):
        # old heap entry: already expanded or found again with fewer conflicts
        s = (entry_cell, entry_t)
        return s in closed or best_c.get(s, entry_c) < entry_c

    while focal or pending:
        # update f_min, and if it went up, move pending nodes into FOCAL
        while open_heap and stale(open_heap[0][2], open_heap[0][3], open_heap[0][4]):
            heapq.heappop(open_heap)
        if not open_heap:
            break
        new_min = open_heap[0][0]
        if new_min > f_min:
            f_min = new_min
            while pending and pending[0][0] <= w * f_min:
                f, e, cell, t, c = heapq.heappop(pending)
                if not stale(cell, t, c):
                    heapq.heappush(focal, (c, f, -t, e, cell, t))
        if not focal:
            continue
        # expand the node in FOCAL with the fewest conflicts
        c, f, _, _, cell, t = heapq.heappop(focal)
        if stale(cell, t, c):
            continue
        closed.add((cell, t))
        expanded += 1
        if expanded % 1024 == 0 and time.perf_counter() > deadline:
            break

        if cell == goal and t > goal_blocked_until:
            stats["low_level_expanded"] = stats.get("low_level_expanded", 0) + expanded
            path, s = [], (cell, t)
            while s is not None:
                path.append(s[0])
                s = parent[s]
            return path[::-1], f_min

        if t >= max_time:
            continue
        for nxt in moves[cell]:
            if nxt not in h or (nxt, t + 1) in cons.vertex or (cell, nxt, t) in cons.edge:
                continue
            nc = c + table.step(cell, nxt, t)
            if nxt == goal:     # if we park here, robots passing later will hit us
                nc_goal = nc + table.after_arrival(goal, t + 1)
            else:
                nc_goal = nc
            s = (nxt, t + 1)
            key_c = nc_goal if nxt == goal else nc
            if s in closed or key_c >= best_c.get(s, float("inf")):
                continue
            best_c[s] = key_c
            parent[s] = (cell, t)
            push(nxt, t + 1, key_c)

    stats["low_level_expanded"] = stats.get("low_level_expanded", 0) + expanded
    return None, None


# ---------- high level ----------
def solve(grid, starts, goals, deadline, w=1.05):
    k = len(starts)
    stats = {"high_level_expanded": 0, "high_level_generated": 0, "low_level_calls": 0,
             "low_level_expanded": 0, "root_conflicts": 0, "w": w}
    hs = [bfs_distances(grid, g) for g in goals]

    # root: plan robots one by one, each one tries to avoid the ones already planned
    # (different from CBS root where everyone ignores everyone)
    cons = [Constraints() for _ in range(k)]
    paths = [None] * k
    lbs = [0] * k
    for i in range(k):
        stats["low_level_calls"] += 1
        p, lb = focal_astar(grid, starts[i], goals[i], cons[i], hs[i],
                            ConflictTable(paths, i), w, deadline, stats)
        if p is None:
            return None, stats
        paths[i], lbs[i] = p, lb
    n_conf = count_conflicts(paths)
    stats["root_conflicts"] = n_conf

    tick = itertools.count()
    # used a dict for nodes here bc it needs more fields than CTNode
    root = {"cost": sum(path_cost(p) for p in paths), "lb": sum(lbs), "conf": n_conf,
            "cons": cons, "paths": paths, "lbs": lbs, "id": next(tick)}
    open_heap = [(root["lb"], root["id"], root)]     # sorted by LB
    pending = []                                     # not in FOCAL yet, sorted by cost
    focal = [(root["conf"], root["cost"], root["id"], root)]
    done = set()
    lb_min = root["lb"]
    stats["high_level_generated"] = 1

    def push(node):
        heapq.heappush(open_heap, (node["lb"], node["id"], node))
        if node["cost"] <= w * lb_min:
            heapq.heappush(focal, (node["conf"], node["cost"], node["id"], node))
        else:
            heapq.heappush(pending, (node["cost"], node["id"], node))

    while True:
        if time.perf_counter() > deadline:
            return None, stats
        # throw away already expanded nodes on top of OPEN
        while open_heap and open_heap[0][1] in done:
            heapq.heappop(open_heap)
        if not open_heap:
            return None, stats
        # LB_min went up -> more nodes can go into FOCAL
        if open_heap[0][0] > lb_min:
            lb_min = open_heap[0][0]
            while pending and pending[0][0] <= w * lb_min:
                _, nid, node = heapq.heappop(pending)
                if nid not in done:
                    heapq.heappush(focal, (node["conf"], node["cost"], nid, node))
        while focal and focal[0][2] in done:
            heapq.heappop(focal)
        if not focal:   # shouldn't happen, just in case take the best LB node
            node = open_heap[0][2]
        else:
            node = heapq.heappop(focal)[3]
        done.add(node["id"])
        stats["high_level_expanded"] += 1

        conflict = first_conflict(node["paths"])
        if conflict is None:
            stats["lb"] = lb_min    # save it so we can report cost / LB later
            return node["paths"], stats

        # splitting is the same as CBS, just uses focal A* to replan
        for agent in (conflict.agent_i, conflict.agent_j):
            kind, c = _constraint_for(conflict, agent)
            mine = node["cons"][agent].copy()
            (mine.vertex if kind == "vertex" else mine.edge).add(c)
            stats["low_level_calls"] += 1
            p, lb = focal_astar(grid, starts[agent], goals[agent], mine, hs[agent],
                                ConflictTable(node["paths"], agent), w, deadline, stats)
            if p is None:
                continue
            child_cons = list(node["cons"]); child_cons[agent] = mine
            child_paths = list(node["paths"]); child_paths[agent] = p
            child_lbs = list(node["lbs"]); child_lbs[agent] = lb
            child = {"cost": node["cost"] - path_cost(node["paths"][agent]) + path_cost(p),
                     "lb": node["lb"] - node["lbs"][agent] + lb,
                     "conf": count_conflicts(child_paths),
                     "cons": child_cons, "paths": child_paths, "lbs": child_lbs,
                     "id": next(tick)}
            push(child)
            stats["high_level_generated"] += 1


# fixed w versions so run_experiments.py can call them as module:function
def solve_w1_01(grid, starts, goals, deadline):
    return solve(grid, starts, goals, deadline, 1.01)


def solve_w1_05(grid, starts, goals, deadline):
    return solve(grid, starts, goals, deadline, 1.05)


def solve_w1_1(grid, starts, goals, deadline):
    return solve(grid, starts, goals, deadline, 1.1)


def solve_w1_5(grid, starts, goals, deadline):
    return solve(grid, starts, goals, deadline, 1.5)