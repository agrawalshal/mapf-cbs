# low level search: A* for ONE robot over (cell, time) states
# vertex constraints = set of (cell, t)        -> can't be at cell at time t
# edge constraints   = set of (from, to, t)    -> can't move from->to between t and t+1
import heapq
import time
from collections import deque

from mapf.io import neighbors


# neighbor lists per grid, so we don't recompute them on every A* call
# (this was the slowest part, caching made A* ~35% faster)
_NEIGHBOR_CACHE = {}


def neighbor_table(grid):
    # free 4-neighbors of each free cell + the cell itself (= wait)
    hit = _NEIGHBOR_CACHE.get(id(grid))
    if hit is not None and hit[0] is grid:
        return hit[1]
    table = {(r, c): neighbors(grid, (r, c)) + [(r, c)]
             for r in range(len(grid)) for c in range(len(grid[0])) if grid[r][c]}
    _NEIGHBOR_CACHE[id(grid)] = (grid, table)
    return table


def bfs_distances(grid, goal):
    # BFS backwards from the goal -> exact distance from every cell to the goal
    # all moves cost 1 so first time we reach a cell = shortest distance
    # cells that can't reach the goal just aren't in the dict
    # this is the heuristic for A* (admissible since it ignores other robots)
    dist = {goal: 0}
    queue = deque([goal])
    while queue:
        cell = queue.popleft()
        for nxt in neighbors(grid, cell):
            if nxt not in dist:
                dist[nxt] = dist[cell] + 1
                queue.append(nxt)
    return dist


def space_time_astar(grid, start, goal, vertex_constraints, edge_constraints, h,
                     max_time=None, stats=None, parked=None, deadline=None):
    # returns path as list of cells (index = time) or None
    # parked: cell -> time from which it's blocked forever (only PP uses this)
    # deadline: time.perf_counter() value, give up after it
    if start not in h:      # can't reach goal at all
        return None

    # need a time bound or waiting makes the search infinite.
    # after the last constraint nothing is blocked, so last constraint time + size of map
    # is always enough to finish
    latest = max([t for _, t in vertex_constraints] +
                 [t for _, _, t in edge_constraints] + [0])
    if max_time is None:
        max_time = latest + sum(row.count(True) for row in grid) + 1

    # robot stays on its goal forever after arriving, so it can only "finish"
    # after the last constraint on the goal cell. took me a while to get this right,
    # before this it would stop early and then get hit later
    goal_blocked_until = max([t for c, t in vertex_constraints if c == goal] + [-1])
    parked = parked or {}
    if goal in parked:      # someone else is parked on our goal forever
        return None

    # g = t since every action (move or wait) costs 1, so f = t + h
    # 2nd entry = -t so ties go to deeper nodes (usually gets to goal faster)
    moves = neighbor_table(grid)
    expanded = 0
    open_list = [(h[start], 0, start, 0)]
    parent = {(start, 0): None}
    # closed set is (cell, t) not just cell! waiting = same cell at a different time
    closed = set()

    while open_list:
        _, _, cell, t = heapq.heappop(open_list)
        if (cell, t) in closed:
            continue
        closed.add((cell, t))
        expanded += 1
        # check time inside A* too, otherwise one big A* call went way past the 60s limit
        if deadline is not None and expanded % 1024 == 0 and time.perf_counter() > deadline:
            break

        if cell == goal and t > goal_blocked_until:
            if stats is not None:
                stats["low_level_expanded"] = stats.get("low_level_expanded", 0) + expanded
            path = []
            state = (cell, t)
            while state is not None:
                path.append(state[0])
                state = parent[state]
            return path[::-1]

        if t >= max_time:
            continue

        for nxt in moves[cell]:     # 4 moves + wait
            if nxt not in h:        # dead end, can't reach goal from there
                continue
            if (nxt, t + 1) in vertex_constraints:
                continue
            if nxt in parked and t + 1 >= parked[nxt]:
                continue
            if (cell, nxt, t) in edge_constraints:
                continue
            state = (nxt, t + 1)
            # every way to reach (nxt, t+1) costs t+1, so first parent is fine
            if state in parent:
                continue
            parent[state] = (cell, t)
            heapq.heappush(open_list, (t + 1 + h[nxt], -(t + 1), nxt, t + 1))

    if stats is not None:
        stats["low_level_expanded"] = stats.get("low_level_expanded", 0) + expanded
    return None