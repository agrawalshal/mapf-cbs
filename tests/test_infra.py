"""Tests for the provided infrastructure.  These should pass right away."""
from pathlib import Path

from mapf.io import load_map, load_scen, neighbors
from mapf.validate import find_violations, path_cost, sum_of_costs

TOY = Path(__file__).resolve().parent.parent / "data" / "toy"


def test_load_map_and_scen():
    grid = load_map(TOY / "pocket.map")
    assert grid == [[True, True, True], [False, True, False]]
    agents = load_scen(TOY / "pocket-swap.scen")
    assert [a.start for a in agents] == [(0, 0), (0, 2)]   # (row, col)
    assert [a.goal for a in agents] == [(0, 2), (0, 0)]
    assert len(load_scen(TOY / "open4-cross.scen", k=2)) == 2


def test_neighbors():
    grid = load_map(TOY / "pocket.map")
    assert sorted(neighbors(grid, (0, 1))) == [(0, 0), (0, 2), (1, 1)]
    assert neighbors(grid, (1, 1)) == [(0, 1)]


def test_cost_ignores_trailing_waits():
    assert path_cost([(0, 0), (0, 1), (0, 1), (0, 1)]) == 1
    assert path_cost([(0, 0), (0, 0), (0, 1)]) == 2
    assert path_cost([(0, 0)]) == 0


def test_validator_accepts_optimal_pocket_solution():
    grid = load_map(TOY / "pocket.map")
    a = [(0, 0), (0, 0), (0, 1), (0, 2)]                  # waits once, cost 3
    b = [(0, 2), (0, 1), (1, 1), (0, 1), (0, 0)]          # ducks into pocket, cost 4
    assert find_violations(grid, [(0, 0), (0, 2)], [(0, 2), (0, 0)], [a, b]) == []
    assert sum_of_costs([a, b]) == 7


def test_validator_catches_conflicts():
    grid = load_map(TOY / "pocket.map")
    s, g = [(0, 0), (0, 2)], [(0, 2), (0, 0)]
    # vertex conflict in the middle
    bad = find_violations(grid, s, g, [[(0, 0), (0, 1), (0, 2)], [(0, 2), (0, 1), (0, 0)]])
    assert any("vertex" in p for p in bad)
    # edge (swap) conflict
    bad = find_violations(grid, s, g, [[(0, 0), (0, 0), (0, 1), (0, 2)],
                                       [(0, 2), (0, 1), (0, 0)]])
    assert any("edge" in p for p in bad)
    # walking into an obstacle / jumping
    bad = find_violations(grid, s[:1], g[:1], [[(0, 0), (1, 0), (0, 2)]])
    assert bad


def test_validator_catches_agent_parked_on_goal():
    grid = [[True, True, True]]
    # agent 0 finishes at (0,1) at t=1 and stays; agent 1 walks through it at t=2
    s, g = [(0, 0), (0, 2)], [(0, 1), (0, 0)]
    paths = [[(0, 0), (0, 1)], [(0, 2), (0, 2), (0, 1), (0, 0)]]
    assert any("vertex" in p for p in find_violations(grid, s, g, paths))
