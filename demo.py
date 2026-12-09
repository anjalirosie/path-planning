"""Generate the demo media in media/: A* search animation, RRT* tree animation,
and an A*-vs-Dijkstra comparison image.

Run:  python demo.py
"""
from __future__ import annotations

import io

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from planners import astar, make_map, rrt_star
from planners.astar import zero

START, GOAL = (5, 5), (54, 54)  # (row, col)


def fig_to_array(fig) -> np.ndarray:
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=80)
    buf.seek(0)
    return imageio.imread(buf)


def draw_grid(ax, grid, title):
    ax.imshow(grid, cmap="Greys", origin="upper")
    ax.plot(START[1], START[0], "go", ms=10, label="start")
    ax.plot(GOAL[1], GOAL[0], "r*", ms=14, label="goal")
    ax.set_title(title)
    ax.set_xticks([]); ax.set_yticks([])


def astar_gif(grid, path="media/astar.gif", n_frames=40):
    res = astar(grid, START, GOAL)
    frames = []
    for k in np.linspace(1, len(res.expanded), n_frames).astype(int):
        fig, ax = plt.subplots(figsize=(5, 5))
        draw_grid(ax, grid, f"A*: expanded {k} nodes")
        e = np.array(res.expanded[:k])
        ax.scatter(e[:, 1], e[:, 0], s=6, c="tab:blue", alpha=0.5)
        frames.append(fig_to_array(fig)); plt.close(fig)
    fig, ax = plt.subplots(figsize=(5, 5))
    draw_grid(ax, grid, f"A*: path cost {res.cost:.1f}")
    e = np.array(res.expanded); p = np.array(res.path)
    ax.scatter(e[:, 1], e[:, 0], s=6, c="tab:blue", alpha=0.3)
    ax.plot(p[:, 1], p[:, 0], "-", c="orange", lw=3)
    final = fig_to_array(fig); plt.close(fig)
    frames += [final] * 15  # hold the final frame
    imageio.mimsave(path, frames, duration=0.08, loop=0)
    print("wrote", path)


def rrt_gif(grid, path="media/rrt_star.gif"):
    frames = []
    for iters in [200, 400, 700, 1000, 1500, 2500, 4000, 6000]:
        res = rrt_star(grid, (START[1], START[0]), (GOAL[1], GOAL[0]), iters=iters, seed=1)
        fig, ax = plt.subplots(figsize=(5, 5))
        cost = f"{res.cost:.1f}" if res.path else "no path yet"
        draw_grid(ax, grid, f"RRT* {iters} samples: cost {cost}")
        for i, p in enumerate(res.parents):
            if p >= 0:
                a, b = res.nodes[p], res.nodes[i]
                ax.plot([a[0], b[0]], [a[1], b[1]], c="tab:green", lw=0.4)
        if res.path:
            pp = np.array(res.path)
            ax.plot(pp[:, 0], pp[:, 1], c="orange", lw=3)
        frame = fig_to_array(fig); plt.close(fig)
        frames += [frame] * 4
    frames += [frames[-1]] * 8
    imageio.mimsave(path, frames, duration=0.12, loop=0)
    print("wrote", path)


def compare_png(grid, path="media/astar_vs_dijkstra.png"):
    fig, axes = plt.subplots(1, 2, figsize=(10, 5))
    for ax, (name, h) in zip(axes, [("Dijkstra (h = 0)", zero), ("A* (octile h)", None)]):
        res = astar(grid, START, GOAL) if h is None else astar(grid, START, GOAL, heuristic=h)
        draw_grid(ax, grid, f"{name}\nexpanded {len(res.expanded)} nodes, cost {res.cost:.1f}")
        e = np.array(res.expanded); p = np.array(res.path)
        ax.scatter(e[:, 1], e[:, 0], s=6, c="tab:blue", alpha=0.4)
        ax.plot(p[:, 1], p[:, 0], c="orange", lw=3)
    fig.tight_layout()
    fig.savefig(path, dpi=80); plt.close(fig)
    print("wrote", path)


if __name__ == "__main__":
    maze = make_map("maze")
    astar_gif(maze)
    compare_png(maze)
    rrt_gif(maze)
