"""Collision check and path metrics from saved paths, independent of the planner.

free      no sample of the path (every 0.01 m along the segments) lies in a wall pixel
no-cross  the path may touch a wall pixel but never comes out on the other side of a wall:
          it only passes between maze cells that are joined by an opening
"""
import argparse
import os
import re
import sys
from pathlib import Path

import cv2
import numpy as np

import mazes

PITCH = 11  # 10 px cell + 1 px wall

# Paper, Fig. 8, "Validation": success rate (%) against trajectory length, read by eye from the figure (about +-1)
FIG8 = ((10, 79), (30, 80), (51, 80), (72, 81), (92, 83), (113, 85), (133, 88), (154, 89), (195, 89), (215, 87),
        (236, 85), (256, 83), (277, 82), (298, 78), (318, 73), (338, 72), (359, 68), (380, 59), (400, 57))


def fig8(low, high):
    return np.interp(np.arange(max(low, 10), high), *zip(*FIG8)).mean()


def densify(path):
    parts = [path[:1]]
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.01)))
        parts.append(a + (b - a) * np.linspace(0, 1, count + 1)[1:, None])
    return np.concatenate(parts)


def evaluate(maze, path):
    if np.abs(path).max() > 5.0 + 1e-6:
        return False, False, 1.0
    pixels = np.clip(mazes.to_pixel(densify(path)), 0, 99)
    hit = maze[pixels[:, 0], pixels[:, 1]] > 0
    # The flipped maze has its walls at 0, 11, ..., 99 in both directions.
    inside = pixels[(pixels % PITCH != 0).all(axis=1)]
    cells = inside // PITCH
    crossed = False
    for a, b in zip(cells[:-1], cells[1:]):
        if (a == b).all():
            continue
        if np.abs(a - b).sum() != 1:   # through a corner post
            crossed = True
            break
        low = np.minimum(a, b)
        middle = low * PITCH + 5
        wall = (low[0] * PITCH + PITCH, middle[1]) if a[0] != b[0] else (middle[0], low[1] * PITCH + PITCH)
        if maze[wall] > 0:
            crossed = True
            break
    return not hit.any(), not crossed, hit.mean()


def summary(name, values, groups):
    """Rate with a 95 % interval from resampling whole maps."""
    rng = np.random.default_rng(0)
    ids = np.unique(groups)
    per_map = [values[groups == i] for i in ids]
    boot = [np.concatenate([per_map[k] for k in rng.integers(len(ids), size=len(ids))]).mean()
            for _ in range(2000)]
    low, high = np.percentile(boot, [2.5, 97.5])
    print(f"[check] {name}: {values.sum()}/{len(values)} = {100 * values.mean():.1f} % "
          f"(95 % interval {100 * low:.1f}-{100 * high:.1f})")


def check_dataset(folder, maps, pairs):
    """The checker applied to the authors' own trajectories, and their waypoint spacing."""
    folder = Path(folder)
    ids = sorted(int(re.findall(r"\d+", p.stem)[0]) for p in folder.glob("maze_occu_*.png"))[:maps]
    free, uncrossed, spacing, counts, groups = [], [], [], [], []
    for m in ids:
        maze = cv2.imread(str(folder / f"maze_occu_{m}.png"), cv2.IMREAD_GRAYSCALE)
        for t in range(pairs):
            path = np.load(folder / f"maze_{m}_traj_{t}.npy").T
            a, b, _ = evaluate(maze, path)
            free.append(a)
            uncrossed.append(b)
            counts.append(len(path))
            groups.append(m)
            spacing.extend(np.linalg.norm(np.diff(path, axis=0), axis=1))
    print(f"[check] image values {np.unique(maze)}, shape {maze.shape}")
    print(f"[check] waypoint spacing median {np.median(spacing):.4f} m, waypoints per path "
          f"min/median/mean/max {min(counts)}/{np.median(counts)}/{np.mean(counts):.0f}/{max(counts)}")
    late = np.arange(len(free)) % pairs >= 5
    summary("dataset trajectories free", np.array(free), np.array(groups))
    summary("  number 5 and later", np.array(free)[late], np.array(groups)[late])
    summary("dataset trajectories no-cross", np.array(uncrossed), np.array(groups))


def check_run(name):
    data = np.load(name)
    maps = dict(zip(data["map_ids"], data["maps"]))
    paths = np.split(data["paths"], np.cumsum(data["lengths"])[:-1])
    rows = data["rows"]
    groups, steps, reference = rows[:, 0].astype(int), rows[:, 3], rows[:, 4]
    results = [evaluate(maps[g], p) for g, p in zip(groups, paths)]
    free = np.array([r[0] for r in results])
    uncrossed = np.array([r[1] for r in results])
    fraction = np.array([r[2] for r in results])
    line = np.array([evaluate(maps[g], p[[0, -1]])[0] for g, p in zip(groups, paths)])
    length = np.array([np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in paths])
    problem = rows[:, 1].astype(int)
    ends = max(max(np.abs(p[0] - data["starts"][k]).max(), np.abs(p[-1] - data["goals"][k]).max())
               for p, k in zip(paths, problem))
    print(f"[check] {name}: {len(paths)} paths, {len(maps)} maps, largest end point error {ends:.4f} m")
    summary("free", free, groups)
    summary("no-cross", uncrossed, groups)
    summary("straight line free (trivial problems)", line, groups)
    if (~line).any():
        summary("free, non-trivial problems only", free[~line], groups[~line])
        summary("no-cross, non-trivial problems only", uncrossed[~line], groups[~line])
    print(f"[check] share of path inside walls: mean {100 * fraction.mean():.2f} %")
    if free.any():
        print(f"[check] length / reference path, free paths: median "
              f"{np.median(length[free] / np.maximum(reference[free], 0.1)):.3f}")
    print("[check] by number of waypoints; paper: validation curve of Fig. 8, read from the figure, mean over the range")
    for low, high in ((0, 60), (60, 120), (120, 160), (160, 200), (200, 240), (240, 300), (300, 400), (400, 1000)):
        part = (steps >= low) & (steps < high)
        if part.any():
            paper = f"{fig8(low, high):.0f} %" if high <= 400 else "57 % at 400"
            print(f"[check]   {low}-{high - 1}: n={part.sum()}, free {100 * free[part].mean():.0f} %, "
                  f"no-cross {100 * uncrossed[part].mean():.0f} %, paper {paper}")
    print(f"[check] planning time (descriptive): median {np.median(data['seconds']):.2f} s")
    done = len(paths) > 0 and np.isfinite(data["paths"]).all() and ends < 1e-3
    print(f"[demo] CRITERION 1, the planner runs, finite paths, end points hold: {'PASS' if done else 'FAIL'}")
    reached = free.mean() >= 0.75
    text = f"success rate of Table I (85 %, limit fixed before the first run: free >= 75 %): {100 * free.mean():.1f} %"
    if "random_pairs" in data and not data["random_pairs"]:
        print("[demo] CRITERION 2 does not apply: it is for random start/goal pairs on new mazes")
        return done
    print(f"[demo] CRITERION 2, {text}: {'PASS' if reached else 'FAIL'}")
    strict = os.environ.get("STRICT") == "1"
    print(f"[demo] exit code from criterion 1{' and 2' if strict else ' only; STRICT=1 includes criterion 2'}")
    return done and (reached or not strict)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", help="paths_*.npz, or the dataset folder with --dataset")
    parser.add_argument("--dataset", action="store_true")
    parser.add_argument("--maps", type=int, default=50)
    parser.add_argument("--pairs", type=int, default=20)
    args = parser.parse_args()
    if args.dataset:
        check_dataset(args.source, args.maps, args.pairs)
    else:
        sys.exit(0 if check_run(args.source) else 1)


if __name__ == "__main__":
    main()
