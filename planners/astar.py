"""A* search on an 8-connected occupancy grid.

Key ideas:
* f(n) = g(n) + h(n): cost so far + optimistic estimate of cost to go.
* With an *admissible* heuristic (never overestimates) A* returns an optimal path.
* The octile distance is the exact cost on an empty 8-connected grid, so it is
  admissible and as tight as possible -> fewer nodes expanded than Dijkstra.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

SQRT2 = math.sqrt(2.0)
# (d_row, d_col, step_cost)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


def octile(a, b) -> float:
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def zero(a, b) -> float:
    """Heuristic of 0 turns A* into Dijkstra's algorithm."""
    return 0.0


@dataclass
class SearchResult:
    path: list = field(default_factory=list)      # list of (row, col), start..goal
    cost: float = math.inf
    expanded: list = field(default_factory=list)  # order nodes were expanded (for visualising)


def astar(grid: np.ndarray, start, goal, heuristic=octile) -> SearchResult:
    rows, cols = grid.shape
    start, goal = tuple(start), tuple(goal)
    if grid[start] or grid[goal]:
        raise ValueError("start or goal is inside an obstacle")

    g_cost = {start: 0.0}
    parent = {start: None}
    closed = set()
    # Heap entries: (f, tie_breaker, node). The counter keeps ordering stable
    # and avoids comparing tuples when f values tie.
    counter = 0
    open_heap = [(heuristic(start, goal), counter, start)]
    result = SearchResult()

    while open_heap:
        _, _, node = heapq.heappop(open_heap)
        if node in closed:
            continue          # stale entry: we already found a cheaper route ("lazy deletion")
        closed.add(node)
        result.expanded.append(node)

        if node == goal:
            path = []
            while node is not None:
                path.append(node)
                node = parent[node]
            result.path = path[::-1]
            result.cost = g_cost[goal]
            return result

        r, c = node
        for dr, dc, step in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols) or grid[nr, nc]:
                continue
            # Don't let diagonal moves cut through the corner of an obstacle.
            if dr and dc and (grid[r + dr, c] or grid[r, c + dc]):
                continue
            nxt = (nr, nc)
            new_g = g_cost[node] + step
            if new_g < g_cost.get(nxt, math.inf):
                g_cost[nxt] = new_g
                parent[nxt] = node
                counter += 1
                heapq.heappush(open_heap, (new_g + heuristic(nxt, goal), counter, nxt))

    return result  # no path: empty path, infinite cost
