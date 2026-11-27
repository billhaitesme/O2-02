"""0/2-02 twin - PATROL: a world-frame route of waypoints, approach-and-park at each (rung 3).

Composition of rung 1. What patrol adds over the spectator 'tour' is that the route is in the WORLD
frame (a route is a place, not a dance relative to wherever he happens to stand), it can loop, and
it is SCORED: per-waypoint park error, lap time, and repeatability - the whole patrol run twice
from the same start must reproduce exactly (a deterministic sim), which tests that the controller
carries no hidden state. (A first version compared lap 2 to lap 1; they legitimately differ because
lap 2 begins at the heading he arrived with.) In the IX-D registry patrol is high/approval; that gate lives in the body
agent, not here.

    uv run --with "mujoco<3.12" --with numpy python o2_patrol.py --suite
    uv run --with "mujoco<3.12" --with numpy python o2_patrol.py --route triangle --view
"""
from __future__ import annotations

import argparse
import math

import numpy as np

import o2_gait as G
from o2_nav import TOL, ParkController

DWELL = 2.0          # s at each waypoint; the spectator tour's value, kept for consistency


class PatrolController:
    def __init__(self, route, loops=1, dwell=DWELL, T=None, governor=None, leg_factory=None):
        self.governor = governor
        self.leg_factory = leg_factory            # (target, governor) -> controller; default ParkController
        self.route = [tuple(map(float, p)) for p in route]
        self.loops = loops
        self.dwell = dwell
        self.T = T
        self.i = 0                          # next waypoint index (0..len*loops)
        self.inner = None
        self.parked_t = None
        self.target = None
        self.done, self.backed_up, self.parked_at, self.tol = False, False, None, TOL
        self.arrivals = []                  # (t, waypoint index, final error m)

    def _next(self):
        if self.i >= len(self.route) * self.loops:
            self.done = True
            self.target = None
            return
        self.target = self.route[self.i % len(self.route)]
        if self.leg_factory is not None:
            self.inner = self.leg_factory(self.target, self.governor)
        else:
            self.inner = ParkController(self.target, governor=self.governor,
                                        **({} if self.T is None else {"T": self.T}))
        self.parked_t = None

    def __call__(self, t, pose):
        if self.inner is None and not self.done:
            self._next()
        if self.done:
            return (0.0, 0.0, 0.0)
        cmd = self.inner(t, pose)
        if self.inner.done:
            if self.parked_t is None:
                self.parked_t = t
                ex, ey = self.inner.error(pose)
                self.arrivals.append((t, self.i, math.hypot(ex, ey)))
            elif t - self.parked_t >= self.dwell:
                self.i += 1
                self._next()
        return cmd


def score(v, ctl):
    arr = ctl.arrivals
    n_wp = len(ctl.route)
    laps = []
    for k in range(ctl.loops):
        seg = [a for a in arr if k * n_wp <= a[1] < (k + 1) * n_wp]
        if len(seg) == n_wp:
            t_start = arr[k * n_wp - 1][0] + ctl.dwell if k > 0 else 0.0
            laps.append(seg[-1][0] - t_start)
    errs = [a[2] for a in arr]
    return {
        "waypoints": len(arr), "expected": n_wp * ctl.loops, "complete": ctl.done,
        "max_err_cm": max(errs) * 100 if errs else float("nan"),
        "mean_err_cm": float(np.mean(errs)) * 100 if errs else float("nan"),
        "lap_s": laps,
        "lap_spread_s": (max(laps) - min(laps)) if len(laps) > 1 else 0.0,
        "torque": v["max_torque"], "fell": v["fell"], "elapsed": v["elapsed"],
    }


def fmt(name, s):
    laps = "/".join(f"{x:.1f}" for x in s["lap_s"]) if s["lap_s"] else "--"
    return (f"  {name:<18} {s['waypoints']}/{s['expected']} wp  max err {s['max_err_cm']:4.1f} cm"
            f"  mean {s['mean_err_cm']:4.1f}  laps {laps}s  spread {s['lap_spread_s']:.2f}s"
            f"  tq {s['torque']:4.1f}" + ("  FELL" if s["fell"] else "") + ("" if s["complete"] else "  INCOMPLETE")
            + ("" if s.get("repeat_ok", True) else "  NOT REPEATABLE"))


def passed(s):
    return (s["complete"] and not s["fell"] and s["torque"] <= 23.7 and s["max_err_cm"] <= 2 * TOL * 100
            and s.get("repeat_ok", True))


ROUTES = {
    "triangle":   dict(route=[(1.5, 0.0), (0.75, 1.3), (0.0, 0.0)], loops=2),
    "corridor":   dict(route=[(2.5, 0.0), (0.0, 0.0)], loops=2),            # out and back
    "room square": dict(route=[(2.0, 0.0), (2.0, 2.0), (0.0, 2.0), (0.0, 0.0)], loops=1),
}


def route_seconds(spec):
    pts = [(0.0, 0.0)] + list(spec["route"])
    L = sum(math.dist(pts[i], pts[i - 1]) for i in range(1, len(pts))) * spec["loops"]
    n = len(spec["route"]) * spec["loops"]
    return L / G.SPEED_MIN * 0.6 + n * (DWELL + 8.0)   # generous: creep-speed bound + per-leg settle


def run(name, spec, seconds=None, view=False):
    ctl = PatrolController(spec["route"], loops=spec["loops"])
    secs = seconds if seconds else route_seconds(spec)
    v = G.walk(secs, ctl, view=view, marker=spec["route"][0])
    return score(v, ctl), ctl


def suite(view=False) -> int:
    print("\n  patrol suite")
    print("  " + "-" * 100)
    ok = True
    for name, spec in ROUTES.items():
        s, _ = run(name, spec, view=view)
        s2, _ = run(name, spec, view=view)          # determinism: identical run -> identical score
        s["repeat_ok"] = (abs(s2["elapsed"] - s["elapsed"]) < 1e-9 and s2["waypoints"] == s["waypoints"]
                          and abs(s2["mean_err_cm"] - s["mean_err_cm"]) < 1e-6)
        p = passed(s); ok &= p
        print(fmt(name, s) + ("" if p else "   FAIL"))
    print("  " + "-" * 100)
    print("  " + ("SUITE PASS" if ok else "SUITE FAIL") +
          f"   (pass = every waypoint reached, upright, max park error <= {2*TOL*100:.1f} cm, repeatable, torque <= 23.7)\n")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 patrol")
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--route", choices=list(ROUTES), default="triangle")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--loops", type=int, default=None, help="override the route's loop count (spectator: large)")
    a = ap.parse_args()
    if a.suite:
        return suite(view=a.view)
    secs = a.seconds if (a.seconds or not a.view) else 86400.0
    spec = dict(ROUTES[a.route])
    if a.loops:
        spec["loops"] = a.loops
    s, _ = run(a.route, spec, seconds=secs, view=a.view)
    print(); print(fmt(a.route, s)); print()
    return 0 if passed(s) else 1


if __name__ == "__main__":
    raise SystemExit(main())
