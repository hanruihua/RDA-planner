"""Independent trajectory checks: exact footprint distance, dynamics and limits.

Nothing here uses ir-sim or the planner. States are (x, y, heading) of the rear
axle, the footprint is the 4.6 m x 1.6 m car with a 3 m wheelbase.
"""
import math

import numpy as np

LENGTH, WIDTH, BASE = 4.6, 1.6, 3.0
REAR = (LENGTH - BASE) / 2


def footprint(state):
    x, y, h = state[:3]
    c, s = math.cos(h), math.sin(h)
    pts = [(-REAR, -WIDTH / 2), (LENGTH - REAR, -WIDTH / 2),
           (LENGTH - REAR, WIDTH / 2), (-REAR, WIDTH / 2)]
    return np.array([(x + c * a - s * b, y + s * a + c * b) for a, b in pts])


def _seg_point(p, a, b):
    d = b - a
    t = np.clip(np.dot(p - a, d) / max(np.dot(d, d), 1e-15), 0, 1)
    return float(np.linalg.norm(p - a - t * d))


def _edges(poly):
    return [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]


def _inside(p, poly):
    sign = [np.cross(b - a, p - a) for a, b in _edges(poly)]
    return min(sign) >= 0 or max(sign) <= 0


def _separated(p, q):
    for a, b in _edges(p) + _edges(q):
        n = np.array([-(b - a)[1], (b - a)[0]])
        pp, qq = p @ n, q @ n
        if pp.max() < qq.min() or qq.max() < pp.min():
            return True
    return False


def distance(state, obs):
    """Distance footprint-obstacle, 0 if they overlap (circle: negative = depth)."""
    car = footprint(state)
    if obs["type"] == "circle":
        c = np.array(obs["center"], float)
        d = min(_seg_point(c, a, b) for a, b in _edges(car))
        return (-d if _inside(c, car) else d) - obs["radius"]
    poly = np.array(obs["vertex"], float)
    if not _separated(car, poly):
        return 0.0
    return min(min(_seg_point(p, a, b) for p in car for a, b in _edges(poly)),
               min(_seg_point(p, a, b) for p in poly for a, b in _edges(car)))


def check(states, vels, obstacles, dt=0.1, acc=(10, 0.5), vmax=(10, 1), sub=4):
    """states: (n+1, >=3), vels: (n, 2) commands used between them."""
    s = np.array(states, float)[:, :3]
    v = np.array(vels, float).reshape(-1, 2)
    dense = [s[0]]
    for a, b in zip(s[:-1], s[1:]):
        d = b - a
        d[2] = math.atan2(math.sin(d[2]), math.cos(d[2]))
        dense += [a + d * k / sub for k in range(1, sub + 1)]
    clear = [min((distance(p, o) for o in obstacles), default=math.inf) for p in dense]
    k = int(np.argmin(clear))
    # Euler bicycle model; the steering angle acting on the heading may be the
    # current command or, in ir_sim 1.1.7, the previous one: take the better fit
    res = []
    for lag in (0, 1):
        psi = v[:, 1] if lag == 0 else np.r_[0.0, v[:-1, 1]]
        pred = s[:-1] + dt * np.c_[v[:, 0] * np.cos(s[:-1, 2]), v[:, 0] * np.sin(s[:-1, 2]),
                                   v[:, 0] * np.tan(psi) / BASE]
        e = s[1:] - pred
        e[:, 2] = np.arctan2(np.sin(e[:, 2]), np.cos(e[:, 2]))
        res.append(float(np.abs(e).max()) if len(e) else 0.0)
    rate = np.abs(np.diff(v, axis=0)) / dt if len(v) > 1 else np.zeros((1, 2))
    # commands are rounded to 0.01 by the simulator: 0.1 of tolerance on a rate
    return {
        "min_clearance": round(float(min(clear)), 4),
        "at": [round(float(q), 2) for q in dense[k][:2]],
        "collision": bool(min(clear) <= 0),
        "model_residual": round(min(res), 5), "steer_lag": int(np.argmin(res)),
        "max_speed": round(float(np.abs(v[:, 0]).max()), 3),
        "max_steer": round(float(np.abs(v[:, 1]).max()), 3),
        "speed_ok": bool((np.abs(v) <= np.array(vmax) + 0.006).all()),
        "max_acc": round(float(rate[:, 0].max()), 2),
        "max_steer_rate": round(float(rate[:, 1].max()), 2),
        "steer_rate_violations": int((rate[:, 1] > acc[1] + 0.11).sum()),
        "acc_violations": int((rate[:, 0] > acc[0] + 0.11).sum()),
        "path_length": round(float(np.hypot(*np.diff(s[:, :2], axis=0).T).sum()), 2),
    }
