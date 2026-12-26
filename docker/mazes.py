"""Test problems: mazes from the authors' generator, start/goal pairs, reference paths."""
import heapq
import importlib.util
import random
import sys
import types
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent
GENERATOR = REPO / "ROS/2D_Trajectory_data_generator/traj_2d_datagen/src/maze_generation.py"
RES = 0.1       # metres per pixel (maze_generation.py)
ORIGIN = -5.0   # metres


def load_generator():
    """Import the authors' ROS node without ROS; only its maze class is used."""
    for name in ("rospy", "rospkg", "traj_2d_datagen", "traj_2d_datagen.srv", "nav_msgs", "nav_msgs.srv"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["traj_2d_datagen.srv"].map_gen = None
    sys.modules["traj_2d_datagen.srv"].map_genResponse = None
    sys.modules["nav_msgs.srv"].LoadMap = None
    spec = importlib.util.spec_from_file_location("maze_generation", GENERATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.maze_gen()


def make_maze(generator, seed):
    """Occupancy image as in the training data: 0 free, 100 wall, row 0 at y = -5 m."""
    random.seed(seed)
    generator.gen_random_maze()
    image = np.asarray(generator.im)
    return np.where(np.flipud(image) == 0, 100, 0).astype(np.uint8)  # map_server flips and inverts


def to_pixel(points):
    """(x, y) in metres to (row, col)."""
    index = np.floor((np.asarray(points) - ORIGIN) / RES + 1e-6).astype(int)
    return index[..., ::-1]


def sample_free(maze, rng):
    """Uniform free position, as gen_valid_pose() in traj_generation.py."""
    while True:
        point = rng.uniform(-5.0, 5.0, 2)
        if maze[tuple(to_pixel(point))] == 0:
            return point


def reference_path(maze, start, goal, clearance=True):
    """8-connected cheapest path in metres, (N, 2).

    With clearance, cells cost more near walls, with the default costs of the ROS costmap and
    GlobalPlanner that made the training data (inflation 252 * exp(-10 * (d - 0.155)), 50 + 3 * cost).
    """
    source, target = tuple(to_pixel(start)), tuple(to_pixel(goal))
    free = maze == 0
    distance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * RES
    inflation = 252 * np.minimum(1.0, np.exp(-10 * (distance - 0.155)))
    weight = 1 + 3 * inflation / 50 if clearance else np.ones(maze.shape)
    height, width = maze.shape
    best, parent = {source: 0.0}, {}
    queue = [(0.0, source)]
    while queue:
        cost, node = heapq.heappop(queue)
        if node == target:
            break
        if cost > best[node]:
            continue
        row, col = node
        for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            r, c = row + dr, col + dc
            if not (0 <= r < height and 0 <= c < width and free[r, c] and free[row, c] and free[r, col]):
                continue
            new = cost + (1.41421356 if dr and dc else 1.0) * weight[r, c]
            if new < best.get((r, c), np.inf):
                best[(r, c)], parent[(r, c)] = new, node
                heapq.heappush(queue, (new, (r, c)))
    cells = [target]
    while cells[-1] != source:
        cells.append(parent[cells[-1]])
    points = (np.array(cells[::-1])[:, ::-1] + 0.5) * RES + ORIGIN
    return np.concatenate([[start], points[1:-1], [goal]])


def path_length(path):
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
