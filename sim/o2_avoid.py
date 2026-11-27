"""0/2-02 twin - OBSTACLE AVOIDANCE (rung 5): go around, with the stop governor as the floor.

A local steering layer, not a planner. Each step it samples candidate headings around the
direction to the target, measures clearance along each with the SAME clearance function the
stop governor uses (ground truth or LiDAR rays - a parallel-ray corridor across the body's width,
so "clear" means the body fits, not just the centre line), discards the ones that cannot fit a
stopping distance plus the footprint with one tolerance of extra width - and whose +-10 degree
neighbours cannot either (a 30 degree clear cone) - commits to the side with more room, and takes
the feasible heading closest to the target direction on that side. It then hands the
ParkController a CARROT - a point LOOKAHEAD ahead on that heading - so all of rung 1's parking
behaviour is untouched; when the straight line to the target is clear, the carrot IS the target.
The shared asymmetric acceleration limiter (o2_nav) smooths the output.

Derived, not picked:
  * LOOKAHEAD = stopping distance at cruise + footprint = V_CRUISE^2 / (2 a_brake) + R_FOOT
    = 0.115 + 0.340 = 0.455 m. A heading is feasible if its clearance exceeds that.
  * Candidates: every 10 degrees out to +-100 from the target direction - the perpendicular
    (along a wall) plus one step for its cone neighbour. 21 headings.
  * Preference among feasible headings: closest to the target direction. No weights.
Known limit, stated: local steering cannot escape a U-shaped trap without a map. That scenario is
in the suite as an expected, reported failure (blocked, zero contacts), not hidden.

    uv run --with "mujoco<3.12" --with numpy python o2_avoid.py --suite
    uv run --with "mujoco<3.12" --with numpy python o2_avoid.py --suite --rays
    uv run --with "mujoco<3.12" --with numpy python o2_avoid.py --scenario "wall with a way round" --view
"""
from __future__ import annotations

import argparse
import math

import o2_gait as G
from o2_nav import TOL, V_CRUISE, AccelLimiter, ParkController, calibrate_soft
from o2_obstacle import A_BRAKE, R_FOOT, STOP_MARGIN, ObstacleGovernor
from o2_patrol import PatrolController
from o2_world import Box, RayClearance, TruthClearance, World

LOOKAHEAD = V_CRUISE ** 2 / (2 * A_BRAKE) + R_FOOT      # 0.455 m
CAND_STEP = math.radians(10)
# The candidate range must include the direction PERPENDICULAR to the target direction (along a
# wall) plus its cone neighbour. With +-90 the widest candidate was +79 deg when the target sat at
# -11 deg; its cone needed +89 clear, the committed side came up empty, the search fell to the
# other side, and he flip-flopped at the wall for 20 s (traced 2026-08-22).
CAND_MAX = math.radians(90) + CAND_STEP
# Steering clears headings with ONE TOLERANCE of extra corridor width over the governor. Traced:
# the governor zeroed him with the nearest surface 37.7 cm away because a lateral ray origin sat
# 3 cm off a box face - a 3 degree difference between the carrot heading and the realised motion.
STEER_MARGIN = TOL


class AvoidController:
    """Park at `target`, steering around whatever the clearance function reports."""

    def __init__(self, target, clearance, governor=None, T=None):
        self.target = (float(target[0]), float(target[1]))
        self.clearance = clearance
        self.governor = governor
        self.inner = ParkController(self.target, governor=governor, calibrate=False,
                                    **({} if T is None else {"T": T}))
        self.limiter = AccelLimiter()
        self.done, self.backed_up, self.parked_at, self.tol = False, False, None, TOL
        self.carrot = self.target
        self.detours = 0                      # steps where the chosen heading was not the target's
        self.blocked_steps = 0                # steps with NO feasible heading at all
        self.side = 0                         # +1 left / -1 right once committed; 0 = straight line clear
        # (A heading slew at YAW_MAX was tried 2026-08-22 and REJECTED: far too slow to corner -
        # three of four targets unreachable. The carrot is allowed to be discontinuous; the shared
        # acceleration limiter handles the magnitudes.)

    def attach(self, model, data):
        self.clearance.attach(model, data)
        if self.governor is not None:
            self.governor.attach(model, data)

    def error(self, pose):
        """Body-frame error to the REAL target (patrol scores arrivals with this, not the carrot)."""
        x, y, yaw = pose
        dx, dy = self.target[0] - x, self.target[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def _steer(self, pose):
        x, y, _ = pose
        tx, ty = self.target
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return self.target
        base = math.atan2(dy, dx)
        need = min(LOOKAHEAD, dist) + STOP_MARGIN
        # the straight line: clear all the way (or to the target)? then the carrot is the target
        d0 = self.clearance(pose, (dx, dy), margin=STEER_MARGIN)
        if d0 >= min(dist, LOOKAHEAD) + R_FOOT + STOP_MARGIN and d0 >= need:
            self.side = 0                     # straight line clear: forget the committed side
            return self.target
        # COMMIT TO A SIDE. Ties between +k and -k flipped every step (the first version dithered at
        # a wall and never found the way round). When the straight line first blocks, choose the
        # side with more room - the clearance at +-90 degrees - and keep it until the straight line
        # is clear again. The other side is used only if the committed one has no feasible heading.
        if self.side == 0:
            left = self.clearance(pose, (math.cos(base + math.pi / 2), math.sin(base + math.pi / 2)))
            right = self.clearance(pose, (math.cos(base - math.pi / 2), math.sin(base - math.pi / 2)))
            self.side = 1 if left >= right else -1
        # A heading is feasible only if its +-CAND_STEP neighbours are feasible too: a 30-degree
        # clear cone, which at the lookahead is ~8 cm of lateral margin. Without it the steering
        # chose headings whose corridor JUST cleared a box corner; the body had not yet turned
        # onto them, the actual motion grazed the corner, and the stop governor slammed him to a
        # halt - 24-26 Nm of stop-go chatter with zero contacts (measured 2026-08-22).
        def feasible(a):
            return all(self.clearance(pose, (math.cos(a + s_), math.sin(a + s_)), margin=STEER_MARGIN) >= need + R_FOOT
                       for s_ in (0.0, CAND_STEP, -CAND_STEP))
        best = None
        for sign in (self.side, -self.side):
            k = 0
            while k * CAND_STEP <= CAND_MAX + 1e-9:
                a = base + sign * k * CAND_STEP
                if feasible(a):
                    best = a
                    break
                k += 1
            if best is not None:
                break
        if best is None:
            self.blocked_steps += 1
            return (x, y)                     # nowhere to go: hold (the governor keeps it safe)
        self.detours += 1
        L = min(LOOKAHEAD, dist)
        return (x + L * math.cos(best), y + L * math.sin(best))

    def __call__(self, t, pose):
        self.carrot = self._steer(pose)
        self.inner.target = self.carrot
        # the inner may have "parked" at a carrot; release it when the real target is still far
        tx, ty = self.target
        if self.inner.done and math.hypot(tx - pose[0], ty - pose[1]) > 2 * TOL:
            self.inner.done = False
        vx, vy, w = self.inner(t, pose)             # desired units (governor already applied)
        vx, vy, w = self.limiter(t, vx, vy, w)       # no carrot-snap: shared asymmetric limit
        cmd = calibrate_soft(vx, vy, w)
        self.done = self.inner.done and math.hypot(tx - pose[0], ty - pose[1]) <= 2 * TOL
        if self.done and self.parked_at is None:
            self.parked_at = t
        return cmd


# ----------------------------------------------------------------------------- scenarios
def scenarios():
    return {
        "wall with a way round":  dict(world=World([Box(2.0, 0.3, 0.05, 0.9)], "wall_round"),
                                       task=("park", (3.5, 0.0)), expect="reach"),
        "box on route":           dict(world=World([Box(1.5, 0.0, 0.2, 0.2)], "box_route_avoid"),
                                       task=("patrol", [(3.0, 0.0), (0.0, 0.0)]), expect="reach"),
        "corridor with a box":    dict(world=World([Box(2.0, 1.0, 2.5, 0.05), Box(2.0, -1.0, 2.5, 0.05),
                                                    Box(2.2, 0.3, 0.2, 0.2)], "corridor_box"),
                                       task=("park", (4.0, 0.0)), expect="reach"),
        "two boxes staggered":    dict(world=World([Box(1.3, 0.35, 0.2, 0.2), Box(2.4, -0.35, 0.2, 0.2)], "stagger"),
                                       task=("park", (3.5, 0.0)), expect="reach"),
        "U trap (no map)":        dict(world=World([Box(2.2, 0.0, 0.05, 0.9), Box(1.4, 0.9, 0.8, 0.05),
                                                    Box(1.4, -0.9, 0.8, 0.05)], "utrap"),
                                       task=("park", (3.5, 0.0)), expect="blocked"),
    }


def run(name, spec, rays=False, seconds=None, view=False):
    world = spec["world"]
    clearance = RayClearance() if rays else TruthClearance(world)
    gov = ObstacleGovernor(clearance)
    kind, arg = spec["task"]
    if kind == "park":
        ctl = AvoidController(arg, clearance, governor=gov)
        marker = arg
        secs = seconds or 40.0
    else:
        ctl = PatrolController(arg, loops=1, governor=gov,
                               leg_factory=lambda tgt, g: AvoidController(tgt, clearance, governor=g))
        ctl.attach = lambda m, d: (clearance.attach(m, d), gov.attach(m, d))
        marker = arg[0]
        secs = seconds or 60.0
    v = G.walk(secs, ctl, view=view, marker=marker, scene=world.scene_path())
    x, y = v["traj"][-1][1], v["traj"][-1][2]
    tx, ty = (arg if kind == "park" else arg[-1])
    return {"expect": spec["expect"], "reached": bool(ctl.done),
            "final_err_cm": math.hypot(tx - x, ty - y) * 100,
            "contacts": v["obstacle_contact_steps"], "surface_min_cm": gov.min_clear * 100,
            "time_s": (ctl.parked_at if kind == "park" else (ctl.arrivals[-1][0] if getattr(ctl, "arrivals", None) else None)),
            "torque": v["max_torque"], "fell": v["fell"], "elapsed": v["elapsed"]}


def passed(s):
    safe = s["contacts"] == 0 and not s["fell"] and s["torque"] <= 23.7
    if s["expect"] == "reach":
        return safe and s["reached"] and s["final_err_cm"] <= 2 * TOL * 100
    return safe and not s["reached"]


def fmt(name, s):
    tt = f"{s['time_s']:5.1f}s" if s["time_s"] is not None else "  --  "
    return (f"  {name:<22} expect {s['expect']:<7} {'reached' if s['reached'] else 'not':<7} in {tt}"
            f"  final {s['final_err_cm']:6.1f} cm  contacts {s['contacts']:>3}  edge-min {s['surface_min_cm']:6.1f} cm"
            f"  tq {s['torque']:4.1f}" + ("  FELL" if s["fell"] else ""))


def suite(rays=False, view=False) -> int:
    print(f"\n  avoidance suite   clearance = {'LiDAR rays' if rays else 'ground truth'}   lookahead {LOOKAHEAD*100:.1f} cm")
    print("  " + "-" * 112)
    ok = True
    for name, spec in scenarios().items():
        s = run(name, spec, rays=rays, view=view)
        p = passed(s)
        ok &= p
        print(fmt(name, s) + ("" if p else "   FAIL") + ("   (expected: a trap local steering cannot escape)" if spec["expect"] == "blocked" else ""))
    print("  " + "-" * 112)
    print("  " + ("SUITE PASS" if ok else "SUITE FAIL") + "   (reach = gets there with zero contacts; blocked = stays safe and does not pretend)\n")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 obstacle avoidance")
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--rays", action="store_true")
    ap.add_argument("--scenario", choices=list(scenarios()), default="wall with a way round")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--seconds", type=float, default=None)
    a = ap.parse_args()
    if a.suite:
        return suite(rays=a.rays, view=a.view)
    secs = a.seconds if (a.seconds or not a.view) else 86400.0
    s = run(a.scenario, scenarios()[a.scenario], rays=a.rays, seconds=secs, view=a.view)
    print()
    print(fmt(a.scenario, s))
    print()
    return 0 if passed(s) else 1


if __name__ == "__main__":
    raise SystemExit(main())
# build-marker: corridor+limiter
