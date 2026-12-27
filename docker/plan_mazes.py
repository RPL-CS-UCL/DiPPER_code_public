"""Run the authors' planner class with the released weights and save every path."""
import argparse
import re
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

import mazes

sys.path.insert(0, str(mazes.REPO / "ROS/diffusion_2d_planner/src/diffusion"))
from model import diffusion_planner  # noqa: E402

STEP = 0.05  # metres between waypoints of the training trajectories (measured, see check_paths.py)


def middle_window(path):
    """160 consecutive waypoints, 0.05 m apart: what the training loop samples."""
    distance = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    if distance[-1] <= 160 * STEP:
        return None
    at = (distance[-1] - 160 * STEP) / 2 + np.arange(160) * STEP
    return np.stack([np.interp(at, distance, path[:, k]) for k in (0, 1)], axis=1)


def unseen_problems(args):
    generator = mazes.load_generator()
    for m in range(args.maps):
        maze = mazes.make_maze(generator, 100000 + args.seed * 1000 + m)
        rng = np.random.default_rng([args.seed, m])
        for _ in range(args.pairs):
            start, goal = mazes.sample_free(maze, rng), mazes.sample_free(maze, rng)
            path = mazes.reference_path(maze, start, goal, clearance=args.estimate == "clearance")
            if args.window:
                path = middle_window(path)
                if path is None:
                    continue
            yield m, maze, path[0], path[-1], mazes.path_length(path)


def dataset_problems(args):
    """Start, goal and length of trajectories of the released (training) dataset."""
    folder = Path(args.dataset)
    ids = sorted(int(re.findall(r"\d+", p.stem)[0]) for p in folder.glob("maze_occu_*.png"))
    for m in ids[:args.maps]:
        maze = cv2.imread(str(folder / f"maze_occu_{m}.png"), cv2.IMREAD_GRAYSCALE)
        for t in range(5, 5 + args.pairs):  # the first ones are often planned on the previous map
            path = np.load(folder / f"maze_{m}_traj_{t}.npy").T
            if args.window:
                path = middle_window(path)
                if path is None:
                    continue
            yield m, maze, path[0], path[-1], len(path) * STEP


def network_image(maze, mode, other):
    """What the network sees. The notebook reads the PNG with plt.imread, i.e. value / 255."""
    if mode == "wrongmap":
        maze = other
    image = np.repeat(maze[:, :, None], 3, axis=2).astype(np.float64)
    if mode == "trainscale":      # the training cell uses cv2.imread without dividing
        return image
    image = image / 255
    if mode == "server":          # diffusion_2d_planner_server.py: threshold after dividing by 255
        image[image < 0.99] = 0
    return image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True)
    parser.add_argument("--maps", type=int, default=10)
    parser.add_argument("--pairs", type=int, default=10)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--dataset", help="folder of the released dataset; default: new mazes")
    parser.add_argument("--window", action="store_true", help="160-waypoint windows of the reference paths")
    parser.add_argument("--estimate", default="clearance", choices=["clearance", "shortest"],
                        help="reference path that sets the number of waypoints")
    parser.add_argument("--mode", default="paper",
                        choices=["paper", "fixed100", "trainscale", "wrongmap", "server"])
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    device = "cuda" if torch.cuda.is_available() else "cpu"
    planner = diffusion_planner(device=device)
    planner.load_weight(args.weights)
    planner.ema_nets.eval()
    print(f"[demo] weights loaded, device {device}, mode {args.mode}")

    problems = list(dataset_problems(args) if args.dataset else unseen_problems(args))
    ids = sorted({p[0] for p in problems})
    images = {p[0]: p[1] for p in problems}
    paths, rows, seconds = [], [], []
    for n, (m, maze, start, goal, length) in enumerate(problems):
        other = images[ids[(ids.index(m) + 1) % len(ids)]]
        steps = 100 if args.mode == "fixed100" else int(np.clip(round(length / STEP / 4) * 4, 12, 600))
        for r in range(args.repeats):
            torch.manual_seed(args.seed * 1000003 + n * 101 + r)
            begin = time.perf_counter()
            path = planner.plan(network_image(maze, args.mode, other), start[None], goal[None], path_steps=steps)
            seconds.append(time.perf_counter() - begin)
            paths.append(path)
            rows.append((m, n, r, steps, length))
        if (n + 1) % 50 == 0:
            print(f"[demo] {n + 1}/{len(problems)} problems, median {np.median(seconds):.2f} s per path")
    print(f"[demo] denoising steps used: {len(planner.noise_scheduler.timesteps)}")
    np.savez_compressed(args.out, paths=np.concatenate(paths), lengths=[len(p) for p in paths],
                        rows=np.array(rows), seconds=seconds, random_pairs=not (args.window or args.dataset), map_ids=ids,
                        maps=np.stack([images[i] for i in ids]),
                        starts=np.array([p[2] for p in problems]), goals=np.array([p[3] for p in problems]))


if __name__ == "__main__":
    main()
