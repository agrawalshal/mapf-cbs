# CBS - Conflict-Based Search (Sharon et al. 2015)
# high level: best-first search over a constraint tree (CT), lowest SOC first
# low level: space time A* for one robot with its constraints
# every solver has the same interface: solve(grid, starts, goals, deadline) -> (paths or None, stats)
import heapq
import itertools
import time
from dataclasses import dataclass, field

from mapf.validate import path_cost
from solvers.space_time_astar import bfs_distances, space_time_astar


@dataclass
class Conflict:
    agent_i: int
    agent_j: int
    kind: str       # "vertex" or "edge"
    cells: tuple    # vertex: (cell,)   edge: (from, to) from agent_i's side
    t: int          # vertex: when they collide, edge: swap happens between t and t+1


@dataclass
class Constraints:
    # constraints for one robot
    vertex: set = field(default_factory=set)   # (cell, t)
    edge: set = field(default_factory=set)     # (from, to, t)

    def copy(self):
        return Constraints(set(self.vertex), set(self.edge))


@dataclass(order=True)
class CTNode:
    cost: int        # SOC, this is the priority
    tie_break: int   # counter, heapq crashes comparing lists when costs tie
    constraints: list = field(compare=False)   # one Constraints per robot
    paths: list = field(compare=False)         # one path per robot


def _pos(path, t):
    # robot stays at goal after its path ends
    return path[t] if t < len(path) else path[-1]


def first_conflict(paths):
    # earliest conflict in time, or None if paths are fine
    horizon = max(len(p) for p in paths)
    k = len(paths)
    for t in range(horizon):
        for i in range(k):
            for j in range(i + 1, k):
                # vertex: same cell same time
                if _pos(paths[i], t) == _pos(paths[j], t):
                    return Conflict(i, j, "vertex", (_pos(paths[i], t),), t)
                # edge: they swap cells
                if t + 1 < horizon:
                    a0, a1 = _pos(paths[i], t), _pos(paths[i], t + 1)
                    b0, b1 = _pos(paths[j], t), _pos(paths[j], t + 1)
                    if a0 == b1 and a1 == b0 and a0 != a1:
                        return Conflict(i, j, "edge", (a0, a1), t)
    return None


def count_conflicts(paths):
    # total number of conflicts, only used for analysis (root conflicts vs CT size)
    horizon = max(len(p) for p in paths)
    k = len(paths)
    n = 0
    for t in range(horizon):
        for i in range(k):
            for j in range(i + 1, k):
                if _pos(paths[i], t) == _pos(paths[j], t):
                    n += 1
                elif t + 1 < horizon:
                    a0, a1 = _pos(paths[i], t), _pos(paths[i], t + 1)
                    b0, b1 = _pos(paths[j], t), _pos(paths[j], t + 1)
                    if a0 == b1 and a1 == b0 and a0 != a1:
                        n += 1
    return n


def _constraint_for(conflict, agent):
    # the constraint that keeps `agent` out of this conflict
    if conflict.kind == "vertex":
        return "vertex", (conflict.cells[0], conflict.t)
    # edge: agent_i goes u->v and agent_j goes v->u, each one gets its own direction blocked
    u, v = conflict.cells
    if agent == conflict.agent_i:
        return "edge", (u, v, conflict.t)
    return "edge", (v, u, conflict.t)


def solve(grid, starts, goals, deadline):
    k = len(starts)
    stats = {"high_level_expanded": 0, "high_level_generated": 0,
             "low_level_calls": 0, "low_level_expanded": 0, "root_conflicts": 0}

    # heuristic for each robot, only computed once
    hs = [bfs_distances(grid, g) for g in goals]

    # root node: no constraints, every robot just takes its shortest path
    root_constraints = [Constraints() for _ in range(k)]
    root_paths = []
    for i in range(k):
        stats["low_level_calls"] += 1
        p = space_time_astar(grid, starts[i], goals[i], set(), set(), hs[i],
                             stats=stats, deadline=deadline)
        if p is None:   # robot can't reach its goal at all
            return None, stats
        root_paths.append(p)
    stats["root_conflicts"] = count_conflicts(root_paths)

    counter = itertools.count()
    open_list = [CTNode(sum(path_cost(p) for p in root_paths), next(counter),
                        root_constraints, root_paths)]
    stats["high_level_generated"] = 1

    # TODO: no conflict avoidance table for tie breaking, paper says that's ~2x faster
    while open_list:
        if time.perf_counter() > deadline:
            return None, stats
        node = heapq.heappop(open_list)
        stats["high_level_expanded"] += 1

        conflict = first_conflict(node.paths)
        if conflict is None:
            # no conflicts + popped lowest cost first -> this is optimal
            return node.paths, stats

        # split: 2 children, each one blocks one of the two robots from the conflict
        for agent in (conflict.agent_i, conflict.agent_j):
            kind, c = _constraint_for(conflict, agent)
            # only copy the constraints of the robot we change, others are shared
            child_constraints = list(node.constraints)
            mine = node.constraints[agent].copy()
            (mine.vertex if kind == "vertex" else mine.edge).add(c)
            child_constraints[agent] = mine

            # replan only this one robot
            stats["low_level_calls"] += 1
            new_path = space_time_astar(grid, starts[agent], goals[agent],
                                        mine.vertex, mine.edge, hs[agent], stats=stats,
                                        deadline=deadline)
            if new_path is None:    # no path with these constraints, drop this child
                continue
            child_paths = list(node.paths)
            child_paths[agent] = new_path
            # update cost instead of re-summing everything
            cost = node.cost - path_cost(node.paths[agent]) + path_cost(new_path)
            heapq.heappush(open_list, CTNode(cost, next(counter), child_constraints, child_paths))
            stats["high_level_generated"] += 1

    return None, stats