import math

import numpy as np
import pytest

from planners import astar, make_map, rrt_star
from planners.astar import zero


def test_astar_straight_line_on_empty_map():
    g = make_map("empty", size=20)
    res = astar(g, (5, 2), (5, 12))
    assert res.cost == pytest.approx(10.0)
    assert res.path[0] == (5, 2) and res.path[-1] == (5, 12)


def test_astar_diagonal_cost_is_octile():
    g = make_map("empty", size=20)
    res = astar(g, (2, 2), (12, 7))  # 5 diagonal + 5 straight
    assert res.cost == pytest.approx(5 * math.sqrt(2) + 5)


def test_astar_matches_dijkstra_cost_but_expands_fewer_nodes():
    g = make_map("maze")
    a = astar(g, (5, 5), (54, 54))
    d = astar(g, (5, 5), (54, 54), heuristic=zero)
    assert a.cost == pytest.approx(d.cost)          # both optimal
    assert len(a.expanded) < len(d.expanded)         # heuristic focuses the search


def test_astar_path_is_collision_free_and_connected():
    g = make_map("maze")
    res = astar(g, (5, 5), (54, 54))
    for (r0, c0), (r1, c1) in zip(res.path, res.path[1:]):
        assert not g[r1, c1]
        assert max(abs(r1 - r0), abs(c1 - c0)) == 1


def test_astar_no_path_returns_empty():
    g = make_map("empty", size=20)
    g[10, :] = True                                  # wall splits the map
    res = astar(g, (2, 2), (17, 17))
    assert res.path == [] and math.isinf(res.cost)


def test_astar_rejects_start_in_obstacle():
    g = make_map("empty", size=10)
    with pytest.raises(ValueError):
        astar(g, (0, 0), (5, 5))


def test_rrt_star_path_is_competitive_with_astar():
    g = make_map("maze")
    a = astar(g, (5, 5), (54, 54))
    r = rrt_star(g, (5, 5), (54, 54), iters=4000, seed=1)
    assert r.path, "RRT* should find a path with 4000 samples"
    # RRT* is not limited to 8 grid directions, so with enough samples it can
    # beat the grid-optimal A* cost. Allow a small margin for randomness.
    assert r.cost < 1.05 * a.cost


def test_rrt_star_improves_with_more_samples():
    g = make_map("maze")
    few = rrt_star(g, (5, 5), (54, 54), iters=1500, seed=2)
    many = rrt_star(g, (5, 5), (54, 54), iters=6000, seed=2)
    assert few.path and many.path
    assert many.cost <= few.cost
