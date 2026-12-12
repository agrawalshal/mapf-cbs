# tests for all the solvers - run with: python -m pytest -q tests
# optimal costs for the toy maps were found with exhaustive joint search (joint_astar)
import time
from pathlib import Path

import pytest

from mapf.io import load_map, load_scen
from mapf.validate import assert_valid, sum_of_costs

TOY = Path(__file__).resolve().parent.parent / "data" / "toy"

# (map, scen, optimal SOC)
CASES = [
    ("pocket.map", "pocket-swap.scen", 7),    # 2 robots swap in a corridor, one has to use the side pocket
    ("open4.map", "open4-cross.scen", 16),    # 3 robots, no real conflict so optimal = sum of shortest paths
]


def _implemented(fn, *args):
    # skip instead of fail if a function is still a stub
    try:
        return fn(*args)
    except NotImplementedError:
        pytest.skip("not implemented yet")


def _load(map_file, scen_file):
    grid = load_map(TOY / map_file)
    agents = load_scen(TOY / scen_file)
    return grid, [a.start for a in agents], [a.goal for a in agents]


# ---------- low level ----------

def test_bfs_distances():
    from solvers.space_time_astar import bfs_distances
    grid = load_map(TOY / "pocket.map")
    h = _implemented(bfs_distances, grid, (0, 2))
    assert h[(0, 2)] == 0 and h[(0, 1)] == 1 and h[(1, 1)] == 2 and h[(0, 0)] == 2


def test_space_time_astar_respects_constraints():
    from solvers.space_time_astar import bfs_distances, space_time_astar
    grid = load_map(TOY / "pocket.map")
    h = _implemented(bfs_distances, grid, (0, 2))
    free = _implemented(space_time_astar, grid, (0, 0), (0, 2), set(), set(), h)
    assert free == [(0, 0), (0, 1), (0, 2)]
    # middle cell blocked at t=1 -> has to wait once
    p = space_time_astar(grid, (0, 0), (0, 2), {((0, 1), 1)}, set(), h)
    assert p is not None and len(p) - 1 == 3 and p[1] != (0, 1)
    # goal blocked at t=4 -> can't just stop at the goal at t=2,
    # it would still be sitting there at t=4
    p = space_time_astar(grid, (0, 0), (0, 2), {((0, 2), 4)}, set(), h)
    assert p is not None and len(p) - 1 >= 5 and p[4] != (0, 2)


# ---------- CBS ----------

@pytest.mark.parametrize("map_file,scen_file,optimal", CASES)
def test_cbs_is_valid_and_optimal(map_file, scen_file, optimal):
    from solvers.cbs import solve
    grid, starts, goals = _load(map_file, scen_file)
    paths, stats = _implemented(solve, grid, starts, goals, time.perf_counter() + 10)
    assert paths is not None
    assert_valid(grid, starts, goals, paths)
    assert sum_of_costs(paths) == optimal


def test_first_conflict():
    from solvers.cbs import first_conflict
    # vertex: both in the middle at t=1
    c = _implemented(first_conflict, [[(0, 0), (0, 1), (0, 2)], [(0, 2), (0, 1), (0, 0)]])
    assert (c.agent_i, c.agent_j, c.kind, c.cells, c.t) == (0, 1, "vertex", ((0, 1),), 1)
    # edge (swap): 0 goes (0,0)->(0,1) while 1 goes (0,1)->(0,0), between t=1 and t=2
    c = first_conflict([[(0, 0), (0, 0), (0, 1), (0, 2)], [(0, 2), (0, 1), (0, 0)]])
    assert (c.kind, c.cells, c.t) == ("edge", ((0, 0), (0, 1)), 1)
    # robot 0 is parked on its goal (0,1) and robot 1 walks into it at t=2
    c = first_conflict([[(0, 0), (0, 1)], [(0, 2), (0, 2), (0, 1), (0, 0)]])
    assert (c.kind, c.cells, c.t) == ("vertex", ((0, 1),), 2)
    # the optimal pocket solution should have no conflicts
    assert first_conflict([[(0, 0), (0, 0), (0, 1), (0, 2)],
                           [(0, 2), (0, 1), (1, 1), (0, 1), (0, 0)]]) is None


def test_cbs_room8_matches_example():
    # bigger toy case, 6 robots crossing through a room
    from solvers.cbs import solve
    grid, starts, goals = _load("room8.map", "room8-cross.scen")
    paths, _ = _implemented(solve, grid, starts, goals, time.perf_counter() + 60)
    assert paths is not None
    assert_valid(grid, starts, goals, paths)
    assert sum_of_costs(paths) == 76


# ---------- baselines ----------

@pytest.mark.parametrize("map_file,scen_file,optimal", CASES)
def test_joint_astar_is_optimal(map_file, scen_file, optimal):
    from solvers.joint_astar import solve
    grid, starts, goals = _load(map_file, scen_file)
    paths, _ = _implemented(solve, grid, starts, goals, time.perf_counter() + 30)
    assert paths is not None
    assert_valid(grid, starts, goals, paths)
    assert sum_of_costs(paths) == optimal


@pytest.mark.parametrize("map_file,scen_file,optimal", CASES)
def test_prioritized_is_valid(map_file, scen_file, optimal):
    from solvers.prioritized import solve
    grid, starts, goals = _load(map_file, scen_file)
    paths, _ = _implemented(solve, grid, starts, goals, time.perf_counter() + 30)
    # PP is allowed to fail (incomplete) but if it returns something it has to be valid
    # and it can't be better than optimal
    if paths is not None:
        assert_valid(grid, starts, goals, paths)
        assert sum_of_costs(paths) >= optimal


# ---------- ECBS ----------

ECBS_CASES = [(m, s, o, w) for (m, s, o) in CASES + [("room8.map", "room8-cross.scen", 76)]
              for w in (1.0, 1.05, 1.5)]


@pytest.mark.parametrize("map_file,scen_file,optimal,w", ECBS_CASES)
def test_ecbs_respects_bound(map_file, scen_file, optimal, w):
    from solvers.ecbs import solve
    grid, starts, goals = _load(map_file, scen_file)
    paths, stats = _implemented(solve, grid, starts, goals, time.perf_counter() + 30, w)
    assert paths is not None
    assert_valid(grid, starts, goals, paths)
    soc = sum_of_costs(paths)
    # LB <= optimal <= what ECBS found <= w * optimal
    assert stats["lb"] <= optimal <= soc <= w * optimal + 1e-9
    if w == 1.0:
        assert soc == optimal    # w=1 should just be optimal


# ---------- ICBS ----------

# ICBS should give the exact same cost as CBS, it only changes which conflict gets split
@pytest.mark.parametrize("map_file,scen_file,optimal", CASES + [("room8.map", "room8-cross.scen", 76)])
def test_icbs_is_optimal(map_file, scen_file, optimal):
    from solvers.icbs import solve
    grid, starts, goals = _load(map_file, scen_file)
    paths, stats = _implemented(solve, grid, starts, goals, time.perf_counter() + 30)
    assert paths is not None
    assert_valid(grid, starts, goals, paths)
    assert sum_of_costs(paths) == optimal


# checking the MDD by hand on the pocket map
def test_mdd_on_pocket():
    from solvers.cbs import Constraints
    from solvers.icbs import build_mdd
    from solvers.space_time_astar import bfs_distances
    grid = load_map(TOY / "pocket.map")
    h = bfs_distances(grid, (0, 2))
    # cost 2 -> only one shortest path, so every level has one cell
    levels = _implemented(build_mdd, grid, (0, 0), (0, 2), 2, Constraints(), h)
    assert levels == [{(0, 0)}, {(0, 1)}, {(0, 2)}]
    # cost 3 -> one extra step, robot can wait at the start or in the middle
    levels = build_mdd(grid, (0, 0), (0, 2), 3, Constraints(), h)
    assert levels[1] == {(0, 0), (0, 1)}