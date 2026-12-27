"""Other settings and conventions for the same problems as plan_mazes.py (30 unseen mazes, 10 pairs).

plan() is repeated here for a batch of paths of equal length, so that many variants fit in a short
time; --selftest compares it with the authors' plan() for one path and the same random numbers.
"""
import argparse
import sys
import time

import numpy as np
import torch
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler

import check_paths
import mazes
from plan_mazes import STEP, diffusion_planner

VARIANTS = ["paper", "binary", "trainscale", "costmap", "transposed", "flipped", "train1000", "train1000_scaled",
            "steps0.6", "steps0.8", "steps1.25", "steps1.5", "server", "server100", "server_fixed", "fixed36"]


def costmap(maze):
    """What costmap_2d publishes on /costmap (0-100) for this map: footprint and inflation of the data generator."""
    import cv2
    distance = cv2.distanceTransform((maze == 0).astype(np.uint8), cv2.DIST_L2, 5) * mazes.RES
    cost = np.where(distance <= 0.155, 253, np.floor(252 * np.exp(-10 * (distance - 0.155)))).astype(int)
    cost[maze > 0] = 254
    table = np.array([0] + [1 + (97 * (i - 1)) // 251 for i in range(1, 253)] + [99, 100, -1])
    return table[cost]


def server_image(grid, scale, threshold=0.99):
    """The conversion in diffusion_2d_planner_server.py, with another scale and threshold."""
    image = np.asarray(grid)
    if image.max() > 1:
        image = image / scale
    image[image < threshold] = 0
    return image


def network_image(maze, variant):
    if variant == "binary":
        return maze / 100
    if variant == "trainscale":
        return maze.astype(float)
    if variant == "costmap":
        return costmap(maze) / 255
    if variant == "transposed":
        return maze.T / 255
    if variant == "flipped":
        return maze[::-1] / 255
    if variant == "server":
        return server_image(costmap(maze), 255)
    if variant == "server100":        # only 255 -> 100: also the inscribed cells (99) count as walls
        return server_image(costmap(maze), 100)
    if variant == "server_fixed":     # only real walls (100)
        return server_image(costmap(maze), 100, 0.995)
    return maze / 255


@torch.no_grad()
def denoise(planner, images, starts, goals, steps, variant="paper", generator_seed=0):
    """plan() of the authors for a batch; returns (B, steps, 2) in metres."""
    device, nets = planner.device, planner.ema_nets
    scheduler = planner.noise_scheduler
    if variant.startswith("train1000"):
        scheduler = DDPMScheduler(num_train_timesteps=1000, beta_schedule="squaredcos_cap_v2",
                                  clip_sample=True, prediction_type="epsilon")
    image = torch.tensor(np.stack(images), dtype=torch.float32, device=device)[:, None].repeat(1, 3, 1, 1)
    start = torch.tensor(np.stack(starts) / 5.0, dtype=torch.float32, device=device)
    goal = torch.tensor(np.stack(goals) / 5.0, dtype=torch.float32, device=device)
    condition = torch.cat([nets["vision_encoder"](image), start, goal], dim=-1)
    torch.manual_seed(generator_seed)
    x = torch.randn((len(images), steps, 2), device=device)
    x[:, 0], x[:, -1] = start, goal
    scheduler.set_timesteps(1000)
    for k in scheduler.timesteps:
        t = k / 10 if variant == "train1000_scaled" else k
        noise = nets["noise_pred_net"](sample=x, timestep=t, global_cond=condition)
        x = scheduler.step(model_output=noise, timestep=k, sample=x).prev_sample
        x[:, 0], x[:, -1] = start, goal
    return x.cpu().numpy() * 5.0


def problems(maps, pairs, seed):
    generator = mazes.load_generator()
    for m in range(maps):
        maze = mazes.make_maze(generator, 100000 + seed * 1000 + m)
        rng = np.random.default_rng([seed, m])
        for _ in range(pairs):
            start, goal = mazes.sample_free(maze, rng), mazes.sample_free(maze, rng)
            yield m, maze, start, goal, mazes.path_length(mazes.reference_path(maze, start, goal))


def run(planner, tasks, variant, repeats, max_batch):
    factor = float(variant[5:]) if variant.startswith("steps") else 1.0
    groups = {}
    for n, task in enumerate(tasks):
        count = 36 if variant == "fixed36" else int(np.clip(round(factor * task[4] / STEP / 4) * 4, 12, 900))
        groups.setdefault(count, []).extend([n] * repeats)
    rows = []
    for count, members in sorted(groups.items()):
        for i in range(0, len(members), max_batch):
            part = members[i:i + max_batch]
            paths = denoise(planner, [network_image(tasks[n][1], variant) for n in part], [tasks[n][2] for n in part],
                            [tasks[n][3] for n in part], count, variant, generator_seed=count * 1000 + i)
            for n, path in zip(part, paths):
                free, uncrossed, inside = check_paths.evaluate(tasks[n][1], path)
                rows.append((tasks[n][0], n, tasks[n][4] / STEP, free, uncrossed, inside))
    return np.array(rows, dtype=float)


def report(name, rows, seconds):
    free, length = rows[:, 3], rows[:, 2]
    text = "  ".join(f"{low}-{high}: {100 * free[(length >= low) & (length < high)].mean():3.0f} %"
                     for low, high in ((0, 100), (100, 200), (200, 300), (300, 2000)) if
                     ((length >= low) & (length < high)).any())
    print(f"[variant] {name:17s} free {100 * free.mean():5.1f} %  no-cross {100 * rows[:, 4].mean():5.1f} %  "
          f"n={len(rows)}  by reference length {text}  ({seconds:.0f} s)", flush=True)


def selftest(planner, task):
    steps = int(round(task[4] / STEP / 4) * 4)
    torch.manual_seed(5)
    image = np.repeat((task[1] / 255)[:, :, None], 3, axis=2)
    reference = planner.plan(image, task[2][None], task[3][None], path_steps=steps)
    ours = denoise(planner, [task[1] / 255], [task[2]], [task[3]], steps, generator_seed=5)[0]
    error = np.abs(reference - ours).max()
    print(f"[selftest] largest difference to plan(): {error:.6f} m, "
          f"timesteps used {len(planner.noise_scheduler.timesteps)}")
    return error < 1e-3


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True)
    parser.add_argument("--variants", nargs="+", default=VARIANTS)
    parser.add_argument("--maps", type=int, default=30)
    parser.add_argument("--pairs", type=int, default=10)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--out")
    args = parser.parse_args()
    planner = diffusion_planner(device="cuda" if torch.cuda.is_available() else "cpu")
    planner.load_weight(args.weights)
    planner.ema_nets.eval()
    tasks = list(problems(args.maps, args.pairs, args.seed))
    if not selftest(planner, tasks[0]):
        sys.exit("[selftest] FAIL")
    results = {}
    for variant in args.variants:
        begin = time.time()
        results[variant] = run(planner, tasks, variant, args.repeats, args.batch)
        report(variant, results[variant], time.time() - begin)
    if args.out:
        np.savez_compressed(args.out, **results)


if __name__ == "__main__":
    main()
