"""Run the planner without a display and check every trajectory for contact.

    python docker/demo.py                       # four examples, unmodified, and a negative control
    python docker/demo.py --scenes 2 4 6 8 10   # rectangle and circles of the paper's Fig. 3
    python docker/demo.py --random 0 30         # random circles, seeds 0 to 29
    ... --heading-next                          # the same with the heading of step t+1 (one line changed)

The contact check is docker/checker.py; the collision flag of ir-sim is only printed.
"""
import argparse
import contextlib
import io
import json
import multiprocessing
import os
import runpy
import shutil
import sys
import tempfile
import time
import warnings
from collections import namedtuple

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
EXAMPLES = ["path_track/path_track.py", "corridor/corridor.py", "reverse/reverse.py", "lidar_nav/lidar_path_track.py"]
# Fig. 3 of the paper is the rectangle with the first seven circles; the last ones are only used for 10
CIRCLES = [[20, 34, 1.5], [31, 38, 1], [10, 20, 1], [41, 25, 1], [20, 13, 1], [16, 26, 1], [10, 24, 1], [18, 20, 1],
           [16, 26, 1]]
RECT = [[31, 24], [33, 24], [33, 28], [31, 28]]
START = [10, 40, 1.57]
SUB = 16  # positions checked between two steps


def solver_heading_next():
    """rda_solver.py with one line changed, in assign_state_parameter."""
    with open(os.path.join(ROOT, "RDA_planner", "rda_solver.py")) as f:
        head, name, rest = f.read().partition("def assign_state_parameter(self")
    old, new = "nom_phi = nom_st[2, 0]", "nom_phi = nom_s[2, t+1]"
    if old not in rest:
        sys.exit("--heading-next: the line to change is not in rda_solver.py any more")
    return head + name + rest.replace(old, new, 1)


def use_planner(heading_next):
    """Import the planner of this repository, or a temporary copy with the changed line."""
    root = ROOT
    if heading_next:
        root = tempfile.mkdtemp()
        shutil.copytree(os.path.join(ROOT, "RDA_planner"), os.path.join(root, "RDA_planner"))
        with open(os.path.join(root, "RDA_planner", "rda_solver.py"), "w") as f:
            f.write(solver_heading_next())
    sys.path[:0] = [root, HERE]


def shapes(env):
    out = []
    for o in env.get_obstacle_info_list():
        if o.cone_type == "norm2":
            out.append({"type": "circle", "center": np.squeeze(o.center)[:2].tolist(), "radius": float(o.radius)})
        else:
            out.append({"type": "polygon", "vertex": np.array(o.vertex, float)[:2].T.tolist()})
    return out


def world(obstacles):
    data = {"world": {"height": 42, "width": 42, "step_time": 0.1, "sample_time": 0.1, "offset": [5, 5],
                      "collision_mode": "stop", "control_mode": "auto"},
            "robot": [{"kinematics": {"name": "acker"}, "state": START + [0], "goal": [40, 40, 0], "goal_threshold": 0.3,
                       "shape": {"name": "rectangle", "length": 4.6, "width": 1.6, "wheelbase": 3},
                       "vel_min": [-8, -1], "vel_max": [8, 1]}],
            "obstacle": [{"number": 1, "distribution": {"name": "manual"}, "state": o.get("center", [0, 0, 0]),
                          "shape": {"name": "circle", "radius": o["radius"]} if o["type"] == "circle"
                          else {"name": "polygon", "vertices": o["vertex"]}} for o in obstacles]}
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(data, f)
    return f.name


def random_circles(seed, goal, number=8, spacing=1.0, margin=1.0):
    """Our own choice: the paper does not describe its distribution."""
    import checker
    rng, out = np.random.RandomState(seed), []
    while len(out) < number:
        o = {"type": "circle", "center": rng.uniform([5, 5], [47, 47]).tolist(), "radius": 1.0}
        if all(np.hypot(*np.subtract(o["center"], p["center"])) >= spacing for p in out) \
                and min(checker.distance(START, o), checker.distance(goal, o)) >= margin:
            out.append(o)
    return out


def drive(obstacles, a):
    """The loop of example/path_track/path_track.py, with its parameters, in another scene."""
    import irsim
    from RDA_planner.mpc import MPC
    ref = list(np.load(os.path.join(ROOT, "example/path_track/path_track_ref.npy"), allow_pickle=True))
    if obstacles is None:
        obstacles = random_circles(a["seed"], np.squeeze(ref[-1]).astype(float), spacing=a["spacing"], margin=a["margin"])
    env = irsim.make(world(obstacles), save_ani=False, display=False)
    car = namedtuple("car", "G h cone_type wheelbase max_speed max_acce dynamics")
    r = env.get_robot_info()
    mpc = MPC(car(r.G, r.h, r.cone_type, r.wheelbase, [10, 1], [10, 0.5], "acker"), ref, receding=10,
              sample_time=env.step_time, process_num=a["procs"], iter_num=a["iters"], obstacle_order=True, ro1=a["ro1"],
              max_edge_num=4, max_obs_num=len(obstacles), slack_gain=8, accelerated=not a["two_sided"],
              **({"min_sd": a["sd"], "max_sd": a["sd"]} if a["sd"] else {}))
    places = []
    for _ in range(800):
        vel, info = mpc.control(env.robot.state, 4, [] if a["blind"] else env.get_obstacle_info_list())
        if info["arrive"]:
            break
        env.step(vel)
        places.append(np.squeeze(env.robot.state)[:2].tolist())
        if env.robot.collision_flag or (len(places) > 100 and np.ptp(places[-100:], axis=0).max() < 0.5):
            break  # contact, or less than 0.5 m in 10 s


def job(kind, what, a, queue):
    """One run in its own process, because the planner does not close its process pool."""
    warnings.filterwarnings("ignore")
    use_planner(a["heading_next"])
    import checker
    import irsim.env
    from RDA_planner.mpc import MPC
    rec = {"states": [], "vels": [], "obs": [], "wall": [], "arrive": False, "flag": False, "error": None, "goal": None}
    env_class = irsim.env.EnvBase
    step, control = env_class.step, MPC.control

    def my_step(self, *args, **k):
        if not rec["states"]:
            rec["states"].append(np.squeeze(self.robot.state)[:3].tolist())
        rec["obs"].append(shapes(self))
        r = step(self, *args, **k)
        rec["states"].append(np.squeeze(self.robot.state)[:3].tolist())
        rec["vels"].append(np.squeeze(self.robot._velocity)[:2].tolist())
        rec["arrive"] |= bool(self.robot.arrive_flag)
        rec["flag"] |= bool(self.robot.collision_flag)
        return r

    def my_control(self, *args, **k):
        t0 = time.perf_counter()
        r = control(self, *args, **k)
        rec["wall"].append(time.perf_counter() - t0)
        rec["arrive"] |= bool(r[1]["arrive"])
        rec["goal"] = np.squeeze(self.ref_path[-1])[:2].astype(float).tolist()
        return r

    env_class.step, MPC.control = my_step, my_control
    log = io.StringIO()
    with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
        try:
            if kind == "example":
                path = os.path.join(ROOT, "example", what)
                sys.argv = [path]
                sys.path.insert(0, os.path.dirname(path))
                runpy.run_path(path, run_name="__main__")
            else:
                drive(what, a)
        except Exception as e:  # a failed run is reported, not hidden
            rec["error"] = type(e).__name__ + ": " + str(e)[:200]
    out = {"steps": len(rec["vels"]), "arrive": rec["arrive"], "ir_sim_collision": rec["flag"], "error": rec["error"]}
    if rec["vels"]:
        out.update(checker.check(rec["states"], rec["vels"], rec["obs"][0], sub=SUB))
        out["goal_error"] = round(float(np.hypot(*np.subtract(rec["states"][-1][:2], rec["goal"]))), 2)
        out["ms_per_step"] = round(1e3 * float(np.mean(rec["wall"][1:])), 1)
        out["end"] = [round(q, 1) for q in rec["states"][-1][:2]]
    out["ok"] = bool(rec["vels"] and rec["arrive"] and not out["collision"] and out["goal_error"] < 1)
    queue.put(out)
    queue.close()
    queue.join_thread()
    os._exit(0)


def run(name, kind, what, a, **change):
    a = dict(a, **change)
    context = multiprocessing.get_context("spawn")
    queue = context.Queue()
    p = context.Process(target=job, args=(kind, what, a, queue))
    p.start()
    r = dict(queue.get(timeout=1800), name=name, heading_next=a["heading_next"])
    p.join()
    print("[demo] %-32s arrived: %-5s contact: %-5s least clearance: %6.3f m, %d steps, last position %s, %.0f ms per step%s" % (
        name, r["arrive"], r.get("collision"), r.get("min_clearance", float("nan")), r["steps"], r.get("end"),
        r.get("ms_per_step", float("nan")), ", " + r["error"] if r["error"] else ""), flush=True)
    if a["json"]:
        with open(a["json"], "a") as f:
            f.write(json.dumps(r) + "\n")
    return r


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenes", type=int, nargs="+", help="number of obstacles, 1 to 10")
    p.add_argument("--random", type=int, nargs=2, metavar=("FIRST", "END"))
    p.add_argument("--spacing", type=float, default=1.0, help="random circles: least distance between centres")
    p.add_argument("--margin", type=float, default=1.0, help="random circles: free distance around start and end")
    p.add_argument("--heading-next", action="store_true", help="use the heading of step t+1 with its position")
    p.add_argument("--iters", type=int, default=2)
    p.add_argument("--ro1", type=float, default=300)
    p.add_argument("--procs", type=int, default=4)
    p.add_argument("--sd", type=float, help="fixed safety distance (RDA-II of the paper: 0.5)")
    p.add_argument("--two-sided", action="store_true", help="accelerated=False, the penalty as in the paper")
    p.add_argument("--json", help="append the results to this file")
    a = dict(vars(p.parse_args()), blind=False)
    if a["heading_next"]:
        solver_heading_next()  # stops here if the line is not found
    rect = [{"type": "polygon", "vertex": RECT}]
    circles = [{"type": "circle", "center": c[:2], "radius": c[2]} for c in CIRCLES]
    if a["scenes"] or a["random"]:
        done = [run("%d obstacles" % m, "scene", rect + circles[:m - 1], a) for m in a["scenes"] or []]
        if a["random"]:
            done += [run("random %d" % s, "scene", None, a, seed=s) for s in range(*a["random"])]
        print("[demo] %d of %d scenes solved: last position less than 1 m from the end of the path, no contact" % (sum(r["ok"] for r in done), len(done)))
        return 0
    good = True
    for script in EXAMPLES:
        r = run(script, "example", script, a)
        good &= r["ok"]
    r = run("control: obstacles not given", "scene", rect + circles[:7], a, blind=True)
    good &= bool(r.get("collision"))
    print("[demo] criteria: the four examples end less than 1 m from the end of the path, without contact,")
    print("[demo] and the check finds the contact of the planner that is not told the obstacles")
    print("[demo] RESULT: %s" % ("PASS" if good else "FAIL"))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
