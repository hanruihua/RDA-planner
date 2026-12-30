---
venue: RAL
year: 2023
repo: hanruihua__RDA_planner
url: https://github.com/hanruihua/RDA_planner
commit: b68e2d9
paper: "RDA: An Accelerated Collision Free Motion Planner for Autonomous Navigation in Cluttered Environments"
languages: Python
ros: none
upstream_docker: none
replication_files: "Dockerfile, .dockerignore, docker/ (demo.py, checker.py); all scripts of the full replication are in the branch osrr-replication of our fork"
base_image: python:3.9-slim-bookworm
gpu_required: "no"
data: bundled (scenes and reference paths of the examples); random scenes generated from seeds
demo: "four examples of main, unmodified, with an independent contact check, and a negative control for the check"
run_command: docker build -t rda_planner:demo . && docker run --rm rda_planner:demo
result: partial
result_detail: "v1.0 drives the Fig. 3 scene without contact (own checker, 0.16 m); RDA faster than OBCA at 8 obstacles, 11.5-13.6x wall and 2.0-2.3x ECOS time (paper ~3x); but RDA time grows 3.2x from 2 to 10 obstacles (paper 1.75x), RDA-II is not stuck in v1.0 but touches a corner (it is stuck on main), reverse parking touches a wall, random scenes 0.44 success (paper 0.86, distribution not given): 1 of 5 criterion parts passes"
fixes: "paper version found (tag v1.0 + ir_sim 1.1.7, both still available); three virtual environments for v1.0, dev_lobca (ir-sim 2.2.6) and main (ir-sim 2.4.0); versions of Jan 2023 pinned (cvxpy 1.3.0, setuptools 64.0.2); pynput without evdev and with its dummy backend; forced TkAgg backend of ir-sim replaced by Agg; libtk8.6 for the curve generator"
image_size: 0.9 GB
build_minutes: 2
work_minutes: 205
date: "2026-12-30"
---

## Summary

RDA is an MPC for car-like robots among convex obstacles. It splits the dual form of the collision constraints with ADMM,
so that each obstacle is a small problem of its own. The paper's numerical simulations (Fig. 3, 4, 5 and 10) were rerun with
the authors' code of the time (tag `v1.0`, `ir_sim 1.1.7`) and with their own linearised OBCA (branch `dev_lobca`).

- **Holds:** RDA drives the Fig. 3 scene without contact, along the path drawn in the paper. It is faster than OBCA at every
  number of obstacles: 11.5 to 13.6 times in wall time at 8 obstacles, 2.0 to 2.3 times in ECOS time alone (paper: about 3 times).
  OBCA with a fixed safety distance fails where the paper says, near (31, 32).
- **Does not hold here:** RDA's time grows 3.2 times from 2 to 10 obstacles (paper 1.75); RDA with a fixed safety distance is
  not stuck in `v1.0`, but touches a corner (on the current `main` it is stuck, see "This branch"); the success rate over random scenes is 0.44 (paper 0.86), with a distribution of obstacles that we had to choose.
- **Found:** the solver pairs the position of step t+1 with the heading of step t. With both taken from t+1, three
  collisions in fixed scenes disappear (details below).

Four of the five parts of the criterion fail, so the result is `partial`.

## This branch

The full replication uses three environments. This branch has only one, for the current `main`, because it is the code that
users run. Left out, and available in the branch `osrr-replication` of our fork: the environments of `v1.0` and `dev_lobca`,
the comparison with OBCA, the times against the number of obstacles, the stopping values, and all scripts that make the tables below.

`docker/demo.py` runs the examples unmodified, or the loop and the parameters of `path_track.py` in other scenes, and
`docker/checker.py` computes the distance between car and obstacles at 16 positions per step. Results on `main` (b68e2d9, ir-sim
2.4.0, four worker processes, 2 CPU cores), as released and with the change of the section "Heading of the wrong step":

| Run on `main` | As released | Heading of t+1 |
| --- | --- | --- |
| `path_track` / `corridor` / `reverse` / `lidar_path_track` | 0.161 / 0.117 / 0.106 / 0.281 m | 0.178 / 0.131 / 0.128 / 0.302 m |
| `--scenes 2` / `4` | contact / contact (corner of the rectangle) | 0.597 / 0.597 m |
| `--scenes 6` / `8` / `10` | 0.622 / 0.302 / 0.353 m | 0.595 / 0.325 / 0.345 m |
| `--random 0 30`, solved | 19 of 30 | 18 of 30 (none gained, one lost) |
| `--random 0 30`, contacts | 10 (one more run ended 1.18 m from the end) | 12 |
| `--scenes 8 --sd 0.5` (RDA-II) | stuck at (14.6, 22.8) | reaches the end, 0.403 m |
| `--scenes 8 --sd 0.5 --iters 4 --ro1 200` (values of `v1.0`) | contact at (14.0, 22.7) | reaches the end, 0.333 m |

- The change is one line on `main`, and it also works with several processes, because the workers receive `A R` already
  multiplied. On `dev_lobca` the same line gives the values of the table below. In `v1.0` the workers compute the rotation
  themselves, so the line must be changed there too; `reverse` then ends with 0.04 m and the scene with 8 obstacles is solved.
- RDA-II: on `main`, with the parameters of `path_track.py` (2 iterations, `ro1=300`), it gets stuck among the obstacles of the
  left side, as the paper says, but 5 m from the position in the paper, (10, 20). With the change it is no longer stuck.
- The formula of the paper (`accelerated=False`) with the values of the branch `dev_acce` (`ro1=4`, 3 iterations) solves the
  scene with 8 obstacles (0.057 m). With the fixed 0.5 m it touches the first circle after 31 steps. With `ro1=1` and 7
  iterations both versions have a contact.
- These runs were made after the criterion was judged and change no verdict.

## Repository

Python package `RDA_planner` (`mpc.py`, `rda_solver.py`; CVXPY with ECOS) and ir-sim examples. Versions:

| Code | Date | Simulator | Use here |
| --- | --- | --- | --- |
| tag `v1.0` (bc1d5ae) | 4 Feb 2023 | `ir_sim==1.1.7`, pinned by its `setup.py` | the paper's version: scenes, ablation, stopping value |
| branch `dev_lobca` (468155f) | Jan 2025 | ir-sim 2.2.6 | RDA against linearised OBCA, as the README proposes |
| `main` (b68e2d9) | Oct 2026 | ir-sim 2.4.0 | the current examples |

The Fig. 3 scene is in `v1.0`: its eight obstacles are the rectangle and the first seven circles of `path_track.yaml`.

## Steps

1. Paper read (arXiv v4 and its LaTeX source, for the figures). README, tags, branches and the 11 issues read.
2. Criterion written before the first judged run (a separate file, not in this branch), in short:
   - C1: RDA and OBCA succeed in the Fig. 3 scene; the three `v1.0` scripts, unmodified, reach the end without contact.
   - C2: at 8 obstacles, OBCA/RDA wall time >= 2 in both repeats, and OBCA slower also in ECOS time alone.
   - C3: from 2 to 10 obstacles, OBCA grows >= 2.0 times, RDA <= 2.2 times, and their ratio increases.
   - C4: with the safety distance fixed at 0.5 m, both planners fail; with regularisation, both succeed.
   - C5: 50 random scenes: success 0.86 +- 0.12 at stopping value 0.2, not higher at 20; time at 0.02 >= 1.4 times that at 0.2.
   - Success only if C1, C2 and C3 pass and at most one of C4, C5 fails. It was not changed afterwards; a note only corrects
     its figure numbers, which were off by one.
3. Build. Errors and fixes: `cvxpy 1.3.0 depends on setuptools<=64.0.2` (pinned); `Failed building wheel for evdev`
   (needed by `pynput`, only for keyboard control: installed without dependencies, dummy backend); `libtk8.6.so: cannot open
   shared object file` (the curve generator has a stray `from tkinter import Scale`: library added); ir-sim 2.x forces
   `TkAgg` (replaced by `Agg` in the image).
4. Harness: `rda_eval.py` runs a planner in a scene; `checker.py` recomputes the footprint distance (4 sub-steps), the
   dynamics and the limits without ir-sim; `run_example.py` runs the released scripts unmodified and records them.
   Two faults of our recorder were corrected after the first run of the examples: it did not accept the simulator's own
   arrival flag (`corridor`), and it used a method renamed in ir-sim 2.4 (`main`). No trajectory changed.
5. Judged runs with `--cpus=2`, OBCA and RDA in turn; the second repeat in the reverse order. The host was shared, load 4 to 16.
6. Diagnostic runs, which enter no verdict (`docker/diagnostics.sh` of the full setup).

## Result

| Part | Verdict | Why |
| --- | --- | --- |
| C1 trajectories | FAIL | `reverse` touches the side wall of the parking slot in its last step; everything else passes |
| C2 speed at 8 obstacles | PASS | 13.6 and 11.5 times (wall), 2.3 and 2.0 times (ECOS) |
| C3 growth | FAIL | RDA grows 3.15 and 3.26 times, limit 2.2; OBCA 4.06 and 4.59 |
| C4 fixed safety distance | FAIL | RDA-II reaches the end (0.016 m with the 4 sub-steps of the criterion; with 5 or more sub-steps it touches a corner); OBCA-II collides as expected |
| C5 stopping value | FAIL | success 0.44 at 0.2; time ratio 1.32 |

**Fig. 3 and 4, `v1.0`** (own checker; the simulator's flag agreed in every run)

| Run | Reached the end | Steps | Least clearance |
| --- | --- | --- | --- |
| RDA, Fig. 3 scene, 8 obstacles | yes | 352 | 0.16 m |
| OBCA, same scene | yes | 347 | 0.34 m |
| RDA-II (0.5 m fixed) | yes (paper: stuck at (10, 20)) | 347 | 0.016 m with 4 sub-steps, contact with 5 or more |
| OBCA-II (0.5 m fixed) | no, collision at (32.0, 33.4) (paper: stuck at (31, 32)) | 162 | contact |
| script `path_track` (11 obstacles) | yes | 354 | 0.26 m |
| script `corridor` | yes | 165 | 0.15 m |
| script `reverse` (not in the paper) | contact at the goal | 162 | contact |
| Negative control: RDA not told the obstacles | flagged as a collision | 128 | contact |

**Fig. 5b, seconds per control step** (`dev_lobca`, at most 2 iterations, both planners in the same class; repeat 1 / repeat 2)

| Obstacles | RDA paper | RDA ours (4 processes) | OBCA paper | OBCA ours | Ratio paper | Ratio ours | Ratio ECOS only |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 0.08 | 0.025 / 0.023 | 0.14 | 0.220 / 0.186 | 1.8 | 8.7 / 8.2 | 2.3 / 2.0 |
| 4 | 0.11 | 0.037 / 0.037 | 0.19 | 0.363 / 0.337 | 1.7 | 9.7 / 9.2 | 2.3 / 2.3 |
| 6 | 0.12 | 0.046 / 0.046 | 0.27 | 0.570 / 0.517 | 2.3 | 12.5 / 11.2 | 1.5 / 2.4 |
| 8 | 0.13 | 0.059 / 0.060 | 0.35 | 0.806 / 0.697 | 2.7 | 13.6 / 11.5 | 2.3 / 2.0 |
| 10 | 0.14 | 0.080 / 0.074 | 0.40 | 0.894 / 0.854 | 2.9 | 11.2 / 11.6 | 2.2 / 2.2 |

Paper values are read from the figure. Reading the two ratios:

- The wall ratio flatters RDA. The released OBCA is rebuilt by CVXPY at every iteration (the README says so); ECOS takes
  0.045 s of its 0.81 s. The ratio of ECOS time is the fairer one, with RDA's subproblems added up as if solved one by one.
- The two planners also stop differently: OBCA always used its 2 iterations (threshold 0.02 on the commands, fixed in the code; 60
  steps counted), RDA 1.05 to 1.22 on average (0.2 on the residuals). Per iteration, ECOS takes about 1.3 times longer for OBCA at 8.
- With 2 CPUs the four worker processes do not help: one process needs 0.053 / 0.059 s at 8 obstacles, four need 0.059 / 0.060 s.
- Why RDA grows faster than in the paper: the trajectory problem itself grows from 5.3 to 13.4 ms per iteration between 2 and
  10 obstacles (the paper calls its cost independent of the number), and the per-obstacle problems from 6.5 to 31.9 ms in sum.
  With one free core per obstacle and no overhead, the sum of the trajectory problem and the slowest obstacle problem would grow
  1.95 times, close to the paper's 1.75. This is an estimate from subproblem times, not a measurement.
- At 2 and 4 obstacles RDA of `dev_lobca` hits the corner of the rectangle, and at 4 and 6 OBCA hits the circle at
  (10, 20). Those runs stop early, so their averages cover 146 to 266 steps.

**Fig. 10, 50 random scenes with 8 circles** (`v1.0`)

| Stopping value | 0.02 | 0.2 | 0.5 | 1 | 5 | 20 |
| --- | --- | --- | --- | --- | --- | --- |
| Success, paper | 0.86 | 0.86 | 0.84 | 0.84 | 0.78 | 0.77 |
| Success, ours | 0.46 | 0.44 | 0.42 | 0.36 | 0.36 | 0.36 |
| Time per step, paper (s) | 0.209 | 0.11 | 0.11 | 0.10 | 0.10 | 0.10 |
| Time per step, ours (s) | 0.138 | 0.105 | 0.090 | 0.073 | 0.054 | 0.050 |

The order is the paper's: a larger stopping value costs success and saves time. The level is not. The paper does not say how its
obstacles are distributed; ours are circles of 1 m radius, uniform in the world of the example, centres at least 1 m apart (default
of ir_sim), 1 m free around start and end. 25 of the 50 scenes are solved with no stopping value, and some may have no solution.
In easier scenes (centres at least 6 m apart, 5 m free around start and end; 30 seeds, value 0.2) RDA solved 19 of 30 (0.63), and 18 of
30 with the heading of t+1. So the difference from 0.86 is only partly explained by how crowded our scenes are.

**Heading of the wrong step.** `rda_solver.py` builds the rotation of step t from `nom_s[:, t]` (lines 443 to 460 in `main`, 319 to 331
in `v1.0`) and uses it with the position of step t+1. In the paper, H and I use position and rotation of the same step, and the
authors' OBCA code takes both from t+1 (`opt_solver_lobca.py`, `lobca_cost_cons`). We found no convention or issue that explains the
difference. One possible reason is an approximation: the paper says that the state changes little between two steps when it linearises
the dynamics. In `path_track` of `main` the heading changes by 0.07 rad per step on average and by 0.24 rad at most, which moves the front corners
by 0.27 and 0.9 m. The two subproblems also differ: the trajectory problem evaluates the linearised rotation at the heading of t+1,
which is right to first order, but the obstacle problems and the update of xi use the rotation of step t itself.
With the heading of t+1 (one process):

| Run | As released | Heading of t+1 |
| --- | --- | --- |
| `dev_lobca`, 2 obstacles | collision | success, 0.60 m |
| `dev_lobca`, 4 obstacles | collision | success, 0.60 m |
| `dev_lobca`, 6 / 8 / 10 obstacles | 0.62 / 0.30 / 0.35 m | 0.60 / 0.33 / 0.35 m |
| `v1.0` script `reverse` | contact | success, 0.04 m |
| `v1.0`, 8 obstacles | 0.16 m | 0.32 m |
| `v1.0`, 50 random scenes, value 0.2 | 22 solved | 25 solved (6 gained, 3 lost: no clear difference) |

**Limits between steps.** Speed and steering angle always stay in their bounds, and the recorded states follow the bicycle model
exactly. The rate limits hold only inside the horizon: the first command is not tied to the last one applied (`bound_su_constraints`).
In the Fig. 3 scene 239 of 352 steps change the steering faster than the given 0.5 rad/s, up to 6 rad/s. This is the problem as the
paper writes it (its constraint starts at t = 0), and OBCA does the same; it matters on a real car.

**Current `main` with ir-sim 2.4.0:** `path_track`, `corridor`, `reverse` and `lidar_path_track` end without contact (0.16, 0.12, 0.11
and 0.29 m). `dynamic_obs`, with seven randomly moving
circles of which the planner is given the nearest six, ended without contact in 2 of 6 runs (2 of 5 with the heading of t+1).

Output of the default demo (its PASS covers only the three points it prints, not the criterion above):

```
[demo] RDA: path end reached True, 352 steps, min clearance 0.16 m, 0.194 s per step
[demo] OBCA: 2.262 s per step (ratio 11.7; paper about 3)
[demo] negative control flagged as collision: True
[demo] RESULT: PASS
```

## How to reproduce

This is the full setup, with three environments and all scripts, in the branch `osrr-replication` of our fork. The files of
the present branch are a smaller selection (see "This branch").

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hanruihua__RDA_planner.git
cd hanruihua__RDA_planner
docker build -t rda_planner:demo .
docker run --rm --cpus=2 rda_planner:demo                       # short demo
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=2 -v <out>:/out -e RDA_OUT=/out rda_planner:demo bash docker/run_full.sh      # all tables, about 2 h
docker run --rm --cpus=2 -v <out>:/out -e RDA_OUT=/out rda_planner:demo bash docker/diagnostics.sh   # explanations
```

`docker/summary.py <out>` prints the tables and the verdicts. Trajectories are repeatable; times depend on the machine.

## Limitations / notes

- Not attempted: RDA against TEB in Gazebo (Fig. 7), because the scenes, goals and TEB settings are not released; the point-mass
  planner PMA (Fig. 4, no code); the real robot; CARLA. Only one of the two claims on success rate was therefore tested.
- Containers ran with `--cpus=2 --memory=24g`, no GPU. The paper names no CPU for the simulations; absolute times are not comparable.
- The paper gives eta = 10 and rho = 10; the released defaults are 8 and 200 / 1 (300 in `dev_lobca`), and the code penalises only
  one side of I (`cp.neg`). The author explains this in issue 4 as an engineering improvement. The formula as written, with rho = 10,
  eta = 10 and 10 iterations, collided early in the Fig. 3 scene; we did not tune it, so this says nothing about the paper's settings
  (for the values of `dev_acce` see "This branch").
- The random stream of `dynamic_obs` is not seeded upstream.

## Test of this branch

Fresh clone of this branch, new image (0.9 GB), `--cpus=2 --memory=24g`, no GPU, on 2026-12-30. Four commands:

```
$ docker run --rm rda_planner:demo
[demo] path_track/path_track.py         arrived: True  contact: False least clearance:  0.161 m, 390 steps, last position [29.1, 18.2], 92 ms per step
[demo] corridor/corridor.py             arrived: True  contact: False least clearance:  0.117 m, 185 steps, last position [59.9, 20.0], 54 ms per step
[demo] reverse/reverse.py               arrived: True  contact: False least clearance:  0.106 m, 174 steps, last position [45.7, 11.1], 71 ms per step
[demo] lidar_nav/lidar_path_track.py    arrived: True  contact: False least clearance:  0.281 m, 443 steps, last position [29.0, 18.2], 56 ms per step
[demo] control: obstacles not given     arrived: False contact: True  least clearance: -0.409 m, 30 steps, last position [17.8, 38.4], 26 ms per step
[demo] criteria: the four examples end less than 1 m from the end of the path, without contact,
[demo] and the check finds the contact of the planner that is not told the obstacles
[demo] RESULT: PASS
exit code 0
$ docker run --rm rda_planner:demo python docker/demo.py --scenes 2 4 8
[demo] 2 obstacles                      arrived: False contact: True  least clearance:  0.000 m, 146 steps, last position [36.3, 22.5], 28 ms per step
[demo] 4 obstacles                      arrived: False contact: True  least clearance:  0.000 m, 147 steps, last position [36.2, 22.5], 43 ms per step
[demo] 8 obstacles                      arrived: True  contact: False least clearance:  0.302 m, 379 steps, last position [29.3, 18.1], 64 ms per step
[demo] 1 of 3 scenes solved: last position less than 1 m from the end of the path, no contact
$ docker run --rm rda_planner:demo python docker/demo.py --scenes 2 4 8 --heading-next
[demo] 2 obstacles                      arrived: True  contact: False least clearance:  0.597 m, 351 steps, last position [29.1, 18.2], 28 ms per step
[demo] 4 obstacles                      arrived: True  contact: False least clearance:  0.597 m, 352 steps, last position [29.1, 18.2], 39 ms per step
[demo] 8 obstacles                      arrived: True  contact: False least clearance:  0.325 m, 371 steps, last position [29.1, 18.2], 64 ms per step
[demo] 3 of 3 scenes solved: last position less than 1 m from the end of the path, no contact
$ docker run --rm rda_planner:demo python docker/demo.py --scenes 8 --sd 0.5
[demo] 8 obstacles                      arrived: False contact: False least clearance:  0.426 m, 398 steps, last position [14.6, 22.8], 62 ms per step
[demo] 0 of 1 scenes solved: last position less than 1 m from the end of the path, no contact
```

The default demo passes. Its criteria are only the two that it prints, not the criterion of the replication. The other three commands
judge nothing: "solved" uses the definition that is printed. An earlier version of the image missed `libtk8.6`, and `corridor` and
`reverse` could not start; the library was added.

## Reviewer note (2026-12-30)
Recomputed from the saved trajectories and tables with separate geometry code. Clearances agree (0.160 m for RDA, 0.343 m for OBCA, 0.597 m and 0.302 m in the `dev_lobca` runs), and so do the success rates of the 300 random runs (0.46, 0.44, 0.42, 0.36, 0.36, 0.36; the same with 16 sub-steps), the growth (3.15 and 3.26 against 4.06 and 4.59) and the time ratios (13.6 and 11.5; ECOS 2.3 and 2.0). **One correction:** RDA-II does not pass the scene cleanly. With 5 or more sub-steps between the recorded states it touches an obstacle; the 0.016 m belong to the 4 sub-steps fixed in the criterion. It is not stuck, as the paper says, but it is not safe either; the verdict of C4 is kept as written. The heading of step t with the position of step t+1 was read in `rda_solver.py` (lines 443 to 460, 558 and 559, 654 and 677) and compared with `opt_solver_lobca.py`, which takes both from t+1. The result is `partial`.
