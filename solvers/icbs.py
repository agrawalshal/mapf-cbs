# ICBS - CBS but it picks WHICH conflict to split more carefully (Boyarski et al. 2015)
# I only did the conflict prioritization part, not bypassing
#   cardinal      = both robots' cost goes up if blocked -> split these first
#   semi-cardinal = one robot's cost goes up             -> next
#   non-cardinal  = neither                              -> last
# uses MDDs to check: MDD = all cells a robot can be in at each time on SOME optimal path
# if only one cell at time t -> every optimal path uses it -> blocking it costs +1
# still optimal, any conflict choice works for CBS, this just makes the tree smaller
import heapq
import itertools
import time

from mapf.validate import path_cost
from solvers.cbs import Conflict, Constraints, CTNode, _constraint_for, _pos, count_conflicts
from solvers.space_time_astar import bfs_distances, neighbor_table, space_time_astar


def build_mdd(grid, start, goal, cost, cons, h):
    # levels[t] = cells on some optimal path at time t
    moves = neighbor_table(grid)
    # forward pass: cells reachable at time t that can still reach goal by `cost`
    fwd = [{start}]
    for t in range(cost):
        nxt = set()
        for c in fwd[-1]:
            for n in moves[c]:
                if n in h and t + 1 + h[n] <= cost and (n, t + 1) not in cons.vertex \
                        and (c, n, t) not in cons.edge:
                    nxt.add(n)
        fwd.append(nxt)
    if goal not in fwd[cost]:
        return fwd      # shouldn't happen if cost came from A*
    # backward pass: only keep cells that actually lead to the goal at time `cost`
    levels = [set() for _ in range(cost + 1)]
    levels[cost] = {goal}
    for t in range(cost - 1, -1, -1):
        for c in fwd[t]:
            if any(n in levels[t + 1] and (c, n, t) not in cons.edge for n in moves[c]):
                levels[t].add(c)
    return levels


def _forced(levels, t):
    # is the robot in the same cell at time t on every optimal path?
    if t >= len(levels) - 1:    # already done, parked on goal
        return True
    return len(levels[t]) == 1


def all_conflicts(paths):
    # first conflict for every pair of robots (CBS only looks at one)
    horizon = max(len(p) for p in paths)
    k = len(paths)
    out = []
    for i in range(k):
        for j in range(i + 1, k):
            for t in range(horizon):
                if _pos(paths[i], t) == _pos(paths[j], t):
                    out.append(Conflict(i, j, "vertex", (_pos(paths[i], t),), t))
                    break   # one per pair is enough
                if t + 1 < horizon:
                    a0, a1 = _pos(paths[i], t), _pos(paths[i], t + 1)
                    b0, b1 = _pos(paths[j], t), _pos(paths[j], t + 1)
                    if a0 == b1 and a1 == b0 and a0 != a1:
                        out.append(Conflict(i, j, "edge", (a0, a1), t))
                        break
    return out


def classify(conf, mdd_i, mdd_j):
    # 2 = cardinal, 1 = semi, 0 = non-cardinal
    if conf.kind == "vertex":
        ci, cj = _forced(mdd_i, conf.t), _forced(mdd_j, conf.t)
    else:
        # swap: only forced if the robot has no choice at both t and t+1
        ci = _forced(mdd_i, conf.t) and _forced(mdd_i, conf.t + 1)
        cj = _forced(mdd_j, conf.t) and _forced(mdd_j, conf.t + 1)
    return int(ci) + int(cj)


def solve(grid, starts, goals, deadline):
    k = len(starts)
    stats = {"high_level_expanded": 0, "high_level_generated": 0, "low_level_calls": 0,
             "low_level_expanded": 0, "root_conflicts": 0, "mdds_built": 0,
             "cardinal": 0, "semi_cardinal": 0, "non_cardinal": 0}
    hs = [bfs_distances(grid, g) for g in goals]

    # root is the same as CBS
    root_cons = [Constraints() for _ in range(k)]
    root_paths = []
    for i in range(k):
        stats["low_level_calls"] += 1
        p = space_time_astar(grid, starts[i], goals[i], set(), set(), hs[i],
                             stats=stats, deadline=deadline)
        if p is None:
            return None, stats
        root_paths.append(p)
    stats["root_conflicts"] = count_conflicts(root_paths)

    tick = itertools.count()
    root = CTNode(sum(path_cost(p) for p in root_paths), next(tick), root_cons, root_paths)
    root.mdds = [None] * k      # only built when we actually need one
    open_list = [root]
    stats["high_level_generated"] = 1

    def mdd(node, a):
        if node.mdds[a] is None:
            stats["mdds_built"] += 1
            node.mdds[a] = build_mdd(grid, starts[a], goals[a], len(node.paths[a]) - 1,
                                     node.constraints[a], hs[a])
        return node.mdds[a]

    while open_list:
        if time.perf_counter() > deadline:
            return None, stats
        node = heapq.heappop(open_list)
        stats["high_level_expanded"] += 1

        conflicts = all_conflicts(node.paths)
        if not conflicts:
            return node.paths, stats

        # only real difference from CBS: pick the best conflict
        # cardinal > semi > non, stop as soon as we find a cardinal one
        best, best_kind = conflicts[0], -1
        for conf in conflicts:
            kind = classify(conf, mdd(node, conf.agent_i), mdd(node, conf.agent_j))
            if kind > best_kind:
                best, best_kind = conf, kind
                if kind == 2:
                    break
        stats[["non_cardinal", "semi_cardinal", "cardinal"][best_kind]] += 1

        # splitting is the same as CBS
        for agent in (best.agent_i, best.agent_j):
            kind, c = _constraint_for(best, agent)
            mine = node.constraints[agent].copy()
            (mine.vertex if kind == "vertex" else mine.edge).add(c)
            stats["low_level_calls"] += 1
            p = space_time_astar(grid, starts[agent], goals[agent], mine.vertex, mine.edge,
                                 hs[agent], stats=stats, deadline=deadline)
            if p is None:
                continue
            cons = list(node.constraints); cons[agent] = mine
            paths = list(node.paths); paths[agent] = p
            child = CTNode(node.cost - path_cost(node.paths[agent]) + path_cost(p),
                           next(tick), cons, paths)
            # reuse parent's MDDs except for the robot we replanned
            # NOTE: in narrow maps (room) MDDs get rebuilt a lot, that's why it wasn't faster there
            child.mdds = list(node.mdds)
            child.mdds[agent] = None
            heapq.heappush(open_list, child)
            stats["high_level_generated"] += 1
    return None, stats