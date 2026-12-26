---
venue: ICRA
year: 2024
repo: RPL-CS-UCL__DiPPER_code_public
url: https://github.com/RPL-CS-UCL/DiPPER_code_public
commit: 1f93aee
paper: "DiPPeR: Diffusion-based 2D Path Planner applied on Legged Robots"
languages: Python, Jupyter, C++
ros: "ROS 1 (planner plugin and data generator; not used here)"
upstream_docker: none
replication_files: Dockerfile, docker/ (fetch_weights.sh, run_demo.sh, mazes.py, plan_mazes.py, check_paths.py)
base_image: python:3.9-slim-bookworm
gpu_required: optional
data: "released weights (335 MB, Hugging Face); new mazes from the authors' generator; 50 maps of the released training dataset (3.6 GB zip) for checks"
demo: "authors' plan() with the released weights on 10 unseen mazes x 10 random start/goal pairs, then an independent collision check of the saved paths"
run_command: "docker build -t dipper . && bash docker/fetch_weights.sh <weights> && docker run --rm --init --gpus all --network none -v <weights>:/weights:ro dipper"
result: partial
result_detail: "900 paths on 30 unseen mazes: 37.7 % collision-free (95 % interval 32.6-42.8), paper 85 % on 10 validation mazes; 79 % for paths under 200 waypoints, 10 % above; 201/203 (99 %) when the path has exactly the training length of 160 waypoints"
fixes: "PyTorch cu116 wheels instead of the conda file; diffusers kept at 0.11.1 (it caps the 1000 requested steps at 100); ROS imports of the maze generator stubbed; own estimate of the path length, which the repository leaves to the user"
image_size: 4.0 GB
build_minutes: 16
work_minutes: 343
date: "2026-12-26"
---

## Summary

The released model was run on mazes it had not seen, with the authors' `plan()` unchanged. **The 85 % success rate of Table I
was not reached: 339 of 900 paths (37.7 %) stay in free space.** The rate depends strongly on path length. Below 200
waypoints (10 m) it is 79 % (285 of 360); above that, 10 % (54 of 540). With start and goal exactly one training length apart (160 waypoints),
201 of 203 paths are free, also on unseen mazes. So the released model works, up to a little beyond its training length.
The paper names this limit itself. Its validation maps, start/goal pairs and length estimates are not published, so we
cannot say whether shorter paths, a looser check or another checkpoint explain the difference. Nothing was trained.

## Repository

- Notebook: dataset, network, training and inference. `ROS/diffusion_2d_planner`: ROS 1 plugin; its
  `src/diffusion/model.py` runs without ROS. `ROS/2D_Trajectory_data_generator`: mazes (Kruskal) and trajectories.
- Weights and an example dataset (10,000 maps x 100 trajectories) are open on Hugging Face.

## Steps

1. Image with the package versions of `conda_environment.yaml` that inference needs. No upstream file was changed.
2. Criterion written before the first run: free rate at least 75 % (85 minus 10 points) = reproduced; partial if lower but
   well above the controls. "Free" means no wall pixel on the path, sampled every 0.01 m. A second measure, "no-cross",
   forgives touching a wall but not passing through it. The paper gives no tolerance.
3. The checker was tried on 1000 of the authors' own trajectories: 93.9 % free. Most failures looked at are trajectories
   0 to 2 of a map, whose shape does not fit their map; probably they were planned on the previous one.
4. First run: 18.3 % free. **This was partly our error.** We had set the number of waypoints from the geometric shortest
   path. The authors' trajectories keep away from walls and are 25 % longer (median), and the paper warns that too few
   waypoints give paths through obstacles.
5. New estimate: cheapest path with the default ROS costmap costs. It matches the length of the authors' trajectories
   (ratio 0.997, 5-95 %: 0.977-1.032). Same mazes, pairs, seeds, metrics and thresholds; the correction is dated in the
   criterion file. It was made after seeing the first result, but calibrated on the dataset, not on model output.

## Result

30 unseen mazes, 10 random start/goal pairs each, 3 repeats (the paper: 10 mazes, 10 pairs, 3 repeats):

| Waypoints | Paths | Free |
|---|---|---|
| under 60 | 81 | 80 % |
| 60-119 | 117 | 78 % |
| 120-159 | 90 | 79 % |
| 160-199 | 72 | 81 % |
| 200-239 | 111 | 41 % |
| 240-299 | 165 | 5 % |
| 300 and more | 264 | 0 % |
| **all** | **900** | **37.7 %** (no-cross 38.2 %) |

| Other runs | Paths | Free |
|---|---|---|
| 160-waypoint windows, unseen mazes | 203 | 99.0 % |
| 160-waypoint windows of training trajectories | 194 | 99.0 % |
| Control: network sees another maze (main run on the same 100 cases: 41 %) | 100 | 13 % |
| Straight line from start to goal (trivial cases) | 900 | 9.7 % |
| First run, waypoints from the shortest path (too few) | 900 | 18.3 % |
| Notebook setting, always 100 waypoints | 300 | 8.3 % |

Start and goal are fixed by the code in every path, so reaching the goal says nothing; only the collision check counts.
Planning took 2.0 s (median) on a Quadro P3000, and 4.5 s at exactly 160 waypoints, on a computer with other work; the paper gives
0.4 s on an RTX 3090. This is no test of the speed claim: the other planners were not run.

Output of the default command (a short demo, 100 paths; PASS only means that the planner ran):

```
[demo] weights loaded, device cuda, mode paper
[check] /out/paths_paper.npz: 100 paths, 10 maps, largest end point error 0.0000 m
[check] free: 41/100 = 41.0 % (95 % interval 32.0-49.0)
[check] no-cross: 43/100 = 43.0 % (95 % interval 35.0-51.0)
[check] straight line free (trivial problems): 8/100 = 8.0 % (95 % interval 3.0-14.0)
[demo] RESULT: PASS (the planner ran and the end points hold)
[demo] SUCCESS RATE: free 41.0 %, no-cross 43.0 %; the paper gives 85 % (Table I, validation mazes)
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/RPL-CS-UCL__DiPPER_code_public.git
cd RPL-CS-UCL__DiPPER_code_public
docker build -t dipper .
bash docker/fetch_weights.sh <weights>
docker run --rm --init --gpus all --network none -v <weights>:/weights:ro dipper                       # 4 minutes
docker run --rm --init --gpus all --network none -e MAPS=30 -e REPEATS=3 -v <weights>:/weights:ro dipper  # 40 minutes
```

For the 160-waypoint windows, call `docker/plan_mazes.py --window` and then `docker/check_paths.py`.

## Limitations / notes

- The test mazes are ours, made with the authors' generator. The out-of-distribution maps (89 %) are not released: not tested.
- The number of waypoints comes from a planned reference path, so the planner gets help that a real user must also supply.
- `plan()` asks for 1000 denoising steps, as in the paper, but the released schedule has 100, and 100 are used.
- **Possible bug in the ROS server** (read in the code, node not run): it divides the costmap (at most 100) by 255 and then
  sets everything below 0.99 to 0, so the network always gets an empty map. With that image, 8 of 100 paths were free, as
  many as with a straight line (run with the first, too small number of waypoints; the correct image gave 15 there).
  The server also uses 36 waypoints by default, about 1.8 m at the training spacing.
- The training cell feeds images with values 0-100, the inference cell 0-0.39. This made no difference (15 of 100 in both cases).
- The ROS plugin and the robot experiments were not run.
- `work_minutes` is clock time; about 135 of the 343 minutes were spent waiting for a free GPU.
- Review: free rates of the main, first, window and wrong-map runs recounted from the saved paths with separate code
  (same counts), also with the map transposed or flipped (at most 5.4 %), so the map orientation is right. The ROS server's
  threshold was confirmed in the source.

## Test of this branch

26 December 2026, on a second computer (RTX 3090 shared with other work, 3 CPU cores, 24 GB memory limit), upstream
commit 1f93aee.

**Main run repeated**: 30 mazes x 10 pairs x 3 repeats give the same count, 339 of 900 paths free (37.7 %). Median 0.94 s per
path. The 160-waypoint windows also give the same count, 201 of 203 (187 of them have exactly 160 waypoints, 16 have 156
because of rounding).

**Comparison with Fig. 8 of the paper** (success rate against trajectory length, validation curve, read by eye; this figure
was not used in the sections above):

| Waypoints | Paths | Free, here | Fig. 8 |
|---|---|---|---|
| under 60 | 81 | 80 % | 80 % |
| 60-119 | 117 | 78 % | 83 % |
| 120-159 | 90 | 79 % | 88 % |
| 160-199 | 72 | 81 % | 89 % |
| 200-239 | 111 | 41 % | 87 % |
| 240-299 | 165 | 5 % | 82 % |
| 300-399 | 135 | 0 % | 68 % |
| 400 and more | 129 | 0 % | 57 % at 400 |

With our mix of lengths, the curve of Fig. 8 would give 78 %. So other path lengths alone do not explain the difference.

**The maps and lengths are not the reason either**: with 50 maps, starts, goals and exact waypoint counts of the released
(training) dataset, 121 of 300 paths are free (40.3 %), and none of the 139 with 240 waypoints or more. 160-waypoint windows
of these trajectories: 163 of 166.

**Conventions tried** (`docker/test_variants.py`, the 300 problems of the main run once, unless noted; a batched copy of
`plan()` that agrees with it within 0.3 mm):

| Setting | Free |
|---|---|
| as in the main run | 36.7 % |
| image 0-1 instead of 0-0.39 (100 problems, CPU) | 37 % (main setting 37 %) |
| image = ROS costmap with inflation, as in Fig. 5 | 35.7 % |
| image = walls and inscribed cells of the costmap | 37.7 % |
| 0.6 / 0.8 / 1.25 / 1.5 times the waypoints | 12.0 / 19.0 / 11.3 / 5.7 % |
| always 36 waypoints (default of the ROS server) | 9.3 % |
| 1000-step schedule (50 problems; main setting 42 %) | 0 % |
| the same with the time input divided by 10 (50 problems) | 46 % |
| image of the ROS server (empty) | 10.0 % |
| control: image transposed | 10.0 % |

So the released model was trained with 100 time steps, as in the notebook, and 1000 finer steps change little. No diffusers
version gives 1000 steps with the released settings: up to 0.11.1 the number is capped at 100, from 0.12.0 on it is an error.

**Looser definitions of success** (looked at afterwards, for information; they do not replace the criterion):

| Definition, on the 900 paths | Rate |
|---|---|
| only the waypoints are checked, not the lines between them | 37.8 % |
| touching a wall is allowed, passing through is not | 38.2 % |
| at most 5 % / 10 % of the path inside walls (walls are 1 pixel thin) | 68.0 % / 96.8 % |
| at least one of the 3 repeats is free | 45.7 % |
| the same, only pairs with at most 200 / 240 waypoints | 92.0 % / 81.1 % |

**ROS server** (`docker/test_server_map.py`, CPU, the authors' function with stand-ins for ROS; the node itself was not run).
A costmap message with 2896 occupied cells reaches the network as an image with 0 non-zero cells, because
`map_array/255` is at most 0.39 and the threshold is 0.99. The server reads the topic `/move_base/global_costmap/costmap`, and
`costmap_2d_publisher.cpp` translates the internal costs 253 and 254 to 99 and 100 there. With the internal scale (0-254) the
code would be right, but this scale is never sent. With 100 instead of 255 all 2896 cells arrive. The C++ plugin does not set
`path_steps`, so the server always uses 36 waypoints.

**First trajectories of each map in the dataset**: 400 maps (the first 50 and 350 random ones). Share of collision-free
trajectories on their own map / on the previous map: number 0: 36 / 61 %, number 1: 76 / 22 %, number 2: 95 / 9 %,
from number 3 on: 98 to 99 / 2 to 7 % (4 % on an unrelated map). About 1 % of all trajectories are affected. The dataset has 233 waypoints per trajectory on average
(median 220, 11 % above 400).

**Final test from a fresh clone** (only this log was edited afterwards): the default demo gives 41 of 100 paths free, as on the first
computer; criterion 1 (the planner runs) `PASS`, criterion 2 (free >= 75 %) `FAIL`, exit code 0, and 1 with `STRICT=1`.
On the CPU (3 cores, `MAPS=1`) the demo also runs, with 7.3 s per path. `docker/test_server_map.py` gives the numbers above.

Added for this branch: the comparison with Fig. 8 and the two printed criteria in `check_paths.py`, `test_variants.py`,
`test_server_map.py` and `.dockerignore`. The planning code is unchanged.
