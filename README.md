# Path Planning: A\*, Dijkstra and RRT\* (Python + C++)

Find a collision-free path for a mobile robot from a start to a goal. This repo
implements the two families of planners used in real robots, compares them
on the same maps, and includes a C++ A\* that runs about **20x faster** than
the Python version with identical results.

| A\* search expanding toward the goal | RRT\* tree refining its path |
|---|---|
| ![A* animation](media/astar.gif) | ![RRT* animation](media/rrt_star.gif) |

![A* vs Dijkstra](media/astar_vs_dijkstra.png)

*Same optimal path, but A\*'s heuristic lets it skip about 35% of the nodes Dijkstra expands.*

## What's inside

| File | What it does |
|---|---|
| `planners/astar.py` | A\* on an 8-connected occupancy grid (Dijkstra = A\* with `h = 0`) |
| `planners/rrt_star.py` | RRT\* in continuous 2D space with choose-parent and rewiring |
| `planners/grid.py` | Test maps, plus save/load in a text format the C++ code reads |
| `cpp/astar.cpp` | The same A\* in C++17 with flat arrays |
| `benchmark.py` | Runs Python and C++ A\* on the same maps and checks they agree |
| `demo.py` | Regenerates every image in `media/` |
| `tests/` | 8 pytest tests: optimality, collision-freedom, no-path cases, RRT\* convergence |

## Results

| Map | Python A\* | C++ A\* | Speed-up |
|---|---|---|---|
| 100 x 100 | 5.1 ms | 0.23 ms | 22x |
| 300 x 300 | 44 ms | 2.2 ms | 21x |
| 600 x 600 | 182 ms | 7.8 ms | 23x |

The benchmark asserts that both versions return the same path cost, so the
speed-up comes from the language and data layout, not from a different algorithm.
Timings are from one cloud Linux machine and will vary on yours.

On the maze, A\* finds the grid-optimal cost of **134.2**. RRT\* gets to **128.4**
after 6,000 samples. That isn't a bug: RRT\* can move in any direction, while A\*
is limited to 8 grid directions.

## Run it

```bash
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt

python -m pytest            # run the tests
python demo.py              # regenerate media/

# C++ planner + benchmark (needs CMake and a C++17 compiler)
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build
python benchmark.py
```

## Design choices

- **Occupancy grid as a numpy bool array.** It's the simplest map that real
  robots use (ROS `nav_msgs/OccupancyGrid` is the same idea), and one map
  serves both planners. RRT\* rounds continuous points to cells for collision checks.
- **8-connected grid with the octile heuristic.** Diagonal moves give shorter,
  more natural paths than 4-connected moves. Octile distance is the exact cost on
  an empty 8-connected grid, so it's *admissible* (A\* stays optimal) and as
  tight as possible (A\* expands fewer nodes).
- **No corner cutting.** A diagonal move is blocked if either side cell is an
  obstacle, so the path never squeezes through the corner of a wall.
- **Lazy deletion in the priority queue.** Python's `heapq` has no "decrease key"
  operation, so I push a new entry and skip stale ones when they're popped. It's
  simpler, and in practice it's as fast as the alternatives.
- **Shrinking rewire radius in RRT\*.** The neighbour radius scales as
  `(log n / n)^(1/2)`. That's the rule from Karaman and Frazzoli (2011) that
  guarantees convergence to the optimal path while keeping each step cheap.
- **Fixed random seeds.** Maps and RRT\* runs are reproducible, so tests are stable.
- **C++ only where it pays off.** The search loop is the hot path, so that's what
  I ported. Plotting and tests stay in Python.

## Limitations and next steps

- Plans for a point robot. A real robot would inflate obstacles by its radius first.
- RRT\* uses brute-force nearest-neighbour search (O(n) per sample). A k-d tree would make it O(log n).
- Next ideas: Hybrid A\* for car-like robots, path smoothing, and a ROS 2 `nav_msgs/Path` publisher.

## License

MIT
