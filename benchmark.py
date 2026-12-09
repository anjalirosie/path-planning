"""Compare the Python and C++ A* implementations on the same map.

Run:  python benchmark.py      (build the C++ planner first, see README)
"""
from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import time

from planners import astar, make_map, save_map

BIN = os.path.join(os.path.dirname(__file__), "cpp", "build", "astar_cpp")


def run(size: int):
    grid = make_map("forest", size=size)
    start, goal = (2, 2), (size - 3, size - 3)

    t0 = time.perf_counter()
    py = astar(grid, start, goal)
    py_ms = (time.perf_counter() - t0) * 1000

    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
        save_map(grid, f.name)
    out = subprocess.run([BIN, f.name, *map(str, (*start, *goal)), "5"],
                         capture_output=True, text=True)
    os.unlink(f.name)
    cpp = dict(line.split() for line in out.stdout.splitlines())

    # Same algorithm -> same optimal cost (tiny float differences allowed).
    assert abs(float(cpp["cost"]) - py.cost) < 1e-6, (cpp["cost"], py.cost)
    print(f"{size:>5}x{size:<5} cost {py.cost:9.2f}   python {py_ms:9.1f} ms   "
          f"c++ {float(cpp['ms']):7.2f} ms   speed-up {py_ms / float(cpp['ms']):5.0f}x")


if __name__ == "__main__":
    if not os.path.exists(BIN):
        sys.exit("C++ binary not found. Build it: cmake -S cpp -B cpp/build && cmake --build cpp/build")
    for size in (100, 300, 600):
        run(size)
