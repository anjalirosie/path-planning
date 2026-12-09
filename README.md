# path-planning

Basically Google Maps for a robot. You give it a map with walls and a goal, and it finds a short path that doesn't hit anything.

**Technical side:** A* and RRT* path planners for a 2D grid map, plus a C++ version of A* to see how much faster it is than Python.

![A*](media/astar.gif) ![RRT*](media/rrt_star.gif)

## What's in here

- `planners/astar.py`: A* on an 8-connected grid with the octile distance heuristic. Passing `heuristic=zero` turns it into Dijkstra.
- `planners/rrt_star.py`: RRT* (sample, steer, choose the best parent, rewire).
- `planners/grid.py`: the test maps (maze, forest, empty).
- `cpp/astar.cpp`: the same A* in C++.
- `benchmark.py`: runs both A* versions on the same maps and checks they give the same cost.
- `demo.py`: makes the GIFs in `media/`.

## Results

On the maze, A* and Dijkstra find the same path (cost 134.2), but A* expands about 35% fewer nodes:

![A* vs Dijkstra](media/astar_vs_dijkstra.png)

RRT* got down to 128.4 after 6000 samples, which is lower than A*. That's because A* can only move in 8 directions on the grid, and RRT* can go at any angle.

Python vs C++ A* (same algorithm, same answer):

| map size | Python | C++ |
|---|---|---|
| 100x100 | 5.1 ms | 0.23 ms |
| 300x300 | 44 ms | 2.2 ms |
| 600x600 | 182 ms | 7.8 ms |

So roughly 20x faster.

## Running it

```
pip install -r requirements.txt
python -m pytest
python demo.py

cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build
python benchmark.py
```

## Notes

- Diagonal moves aren't allowed to cut through the corner of a wall.
- Python's `heapq` has no decrease-key, so I push duplicates and skip nodes that are already closed.
- The RRT* rewiring radius shrinks as the tree grows, like in the Karaman & Frazzoli paper.
- Things I'd add next: inflating obstacles by the robot's radius, a k-d tree for RRT* nearest neighbours, and Hybrid A* for car-like robots.
