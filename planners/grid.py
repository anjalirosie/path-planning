"""Occupancy-grid helpers.

A map is a 2D numpy array of bools: True = obstacle, False = free.
Indexing is grid[row, col], and we treat (row, col) as (y, x).
"""
from __future__ import annotations

import numpy as np


def make_map(name: str = "maze", size: int = 60) -> np.ndarray:
    """Build one of a few hand-designed test maps."""
    g = np.zeros((size, size), dtype=bool)
    # Border walls so the robot can't leave the map.
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True

    if name == "empty":
        pass
    elif name == "maze":
        # Three staggered walls with gaps force the planner to weave.
        s = size
        g[int(s * 0.25), : int(s * 0.75)] = True
        g[int(s * 0.50), int(s * 0.25):] = True
        g[int(s * 0.75), : int(s * 0.75)] = True
        g[int(s * 0.1): int(s * 0.25), int(s * 0.5)] = True
    elif name == "forest":
        # Random square "trees" with a fixed seed so results are repeatable.
        rng = np.random.default_rng(3)
        for _ in range(size * size // 120):  # ~13% of cells covered
            r, c = rng.integers(3, size - 6, size=2)
            g[r: r + 4, c: c + 4] = True
        g[1:6, 1:6] = False            # keep start corner clear
        g[-6:-1, -6:-1] = False        # keep goal corner clear
    else:
        raise ValueError(f"unknown map {name!r}")
    return g


def save_map(grid: np.ndarray, path: str) -> None:
    """Save as text: first line 'rows cols', then rows of 0/1 (used by the C++ planner)."""
    with open(path, "w") as f:
        f.write(f"{grid.shape[0]} {grid.shape[1]}\n")
        for row in grid.astype(int):
            f.write("".join(map(str, row)) + "\n")


def load_map(path: str) -> np.ndarray:
    with open(path) as f:
        rows, cols = map(int, f.readline().split())
        data = [list(map(int, line.strip())) for line in f if line.strip()]
    g = np.array(data, dtype=bool)
    assert g.shape == (rows, cols)
    return g
