"""RRT* (optimal Rapidly-exploring Random Tree) in continuous 2D space.

RRT grows a tree by sampling random points and stepping toward them. RRT* adds
two steps that make the path cost converge toward optimal as samples increase:
  1. choose-parent: connect a new node to the neighbour that gives it the lowest cost;
  2. rewire: let nearby nodes switch their parent to the new node if that is cheaper.

Coordinates are (x, y) = (col, row) in grid cells, so the same occupancy grid
used by A* is reused for collision checking.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class RRTResult:
    path: list = field(default_factory=list)   # list of (x, y)
    cost: float = math.inf
    nodes: np.ndarray | None = None             # (N, 2) all tree nodes
    parents: list = field(default_factory=list)


def _free(grid, p) -> bool:
    x, y = p
    r, c = int(round(y)), int(round(x))
    return 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] and not grid[r, c]


def _edge_free(grid, a, b, resolution=0.25) -> bool:
    """Check a straight segment by sampling points along it."""
    d = math.dist(a, b)
    n = max(2, int(d / resolution))
    for t in np.linspace(0.0, 1.0, n):
        if not _free(grid, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))):
            return False
    return True


def rrt_star(grid, start, goal, iters=4000, step=5.0, goal_radius=2.5,
             goal_bias=0.05, gamma=60.0, seed=0) -> RRTResult:
    rng = np.random.default_rng(seed)
    h, w = grid.shape
    nodes = np.zeros((iters + 1, 2))
    nodes[0] = start
    parents = [-1]
    cost = [0.0]
    n = 1
    goal = np.asarray(goal, dtype=float)

    for _ in range(iters):
        # 1. Sample (occasionally sample the goal itself to pull the tree toward it).
        sample = goal if rng.random() < goal_bias else rng.uniform([0, 0], [w - 1, h - 1])

        # 2. Steer from the nearest node toward the sample, at most `step` away.
        d = np.linalg.norm(nodes[:n] - sample, axis=1)
        near_i = int(np.argmin(d))
        direction = sample - nodes[near_i]
        dist = np.linalg.norm(direction)
        if dist < 1e-9:
            continue
        new = nodes[near_i] + direction / dist * min(step, dist)
        if not _edge_free(grid, nodes[near_i], new):
            continue

        # 3. Neighbourhood radius shrinks as the tree grows (r ~ (log n / n)^(1/d)).
        radius = min(gamma * math.sqrt(math.log(n + 1) / (n + 1)), step * 2)
        d_new = np.linalg.norm(nodes[:n] - new, axis=1)
        neighbours = np.flatnonzero(d_new <= radius)

        # 4. Choose the parent that gives the cheapest cost-to-come.
        best_p, best_c = near_i, cost[near_i] + np.linalg.norm(new - nodes[near_i])
        for j in neighbours:
            c = cost[j] + d_new[j]
            if c < best_c and _edge_free(grid, nodes[j], new):
                best_p, best_c = j, c

        nodes[n] = new
        parents.append(best_p)
        cost.append(best_c)
        new_i = n
        n += 1

        # 5. Rewire neighbours through the new node if it makes them cheaper.
        for j in neighbours:
            c = best_c + d_new[j]
            if c < cost[j] and _edge_free(grid, new, nodes[j]):
                parents[j] = new_i
                cost[j] = c
        # (Costs of j's descendants are now stale; we recompute path cost at the end.)

    result = RRTResult(nodes=nodes[:n].copy(), parents=parents)
    # Among nodes that reached the goal region, pick the one with the cheapest
    # true path (walk the parent pointers, so stale costs don't matter).
    best = None
    for i in np.flatnonzero(np.linalg.norm(nodes[:n] - goal, axis=1) <= goal_radius):
        if not _edge_free(grid, nodes[i], goal):
            continue
        path, k = [tuple(goal)], int(i)
        while k != -1:
            path.append(tuple(nodes[k]))
            k = parents[k]
        path = path[::-1]
        c = sum(math.dist(path[m], path[m + 1]) for m in range(len(path) - 1))
        if best is None or c < best[0]:
            best = (c, path)
    if best is not None:
        result.cost, result.path = best
    return result
