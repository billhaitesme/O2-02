"""0/2-02 twin - OBSTACLE STOP (rung 4): a governor that keeps him from walking into things.

Not a behaviour - a GOVERNOR. It wraps any controller (park, follow, patrol) through their
`governor` hook and scales the desired command before calibration. Ground-truth clearance first
(TruthClearance); MuJoCo ray casts from the LiDAR position second (RayClearance) - same governor.

Derived, not picked:
  * Footprint: a disc of radius NOSE_X = 0.340 m, the farthest point of the body from the base
    origin (go2.xml). Conservative sideways, but it makes turning in place next to a wall safe by
    construction.
  * Braking: a free stop from 0.40 m/s was measured to take 16.6 cm (o2_gait braking test), so
    a_brake = v^2 / 2d = 0.48 m/s^2. Allowed speed toward an obstacle is sqrt(2 * a_brake * clearance).
  * Stop margin: TOL (3.7 cm, one gait cycle at the floor) beyond the footprint - inside it, zero.
Contact is MEASURED from MuJoCo's contact list, not inferred from the same geometry the governor uses.

    uv run --with "mujoco<3.12" --with numpy python o2_obstacle.py --suite            # ground truth
    uv run --with "mujoco<3.12" --with numpy python o2_obstacle.py --suite --rays     # LiDAR rays
    uv run --with "mujoco<3.12" --with numpy python o2_obstacle.py --scenario "wall ahead" --view
"""
from __future__ import annotations

import argparse
import math

import o2_gait as G
from o2_follow import NOSE_X, FollowController, Leader
from o2_nav import TOL, ParkController
from o2_patrol import PatrolController
from o2_world import Box, RayClearance, TruthClearance, World

R_FOOT = NOSE_X                      # 0.340 m
A_BRAKE = 0.40 ** 2 / (2 * 0.166)    # 0.48 m/s^2 from the measured 16.6 cm stop at a COMMANDED 0.40 m/s;
                                     # the realised speed was 0.416, which would give 0.52 - so this is
                                     # the conservative side, on purpose (verifier note, 2026-08-21)
STOP_MARGIN = TOL                    # 0.037 m


class ObstacleGovernor:
    """(t, pose, vx, vy, w) -> (vx, vy, w), desired units. Scales translation toward an obstacle
    down to what can still stop before the footprint touches it."""

    def __init__(self, clearance):
        self.clearance = clearance
        self.blocked = False           # True while he is being held at zero by an obstacle
        self.min_clear = math.inf      # closest the FOOTPRINT edge came to a surface (m)
        self.held_s = 0.0
        self._t_prev = None

    def attach(self, model, data):
        self.clearance.attach(model, data)

    def __call__(self, t, pose, vx, vy, w):
        speed = math.hypot(vx, vy)
        if speed < 1e-6:
            self.blocked = False
            self._t_prev = t
            return vx, vy, w
        yaw = pose[2]
        c, s = math.cos(yaw), math.sin(yaw)
        dxw, dyw = c * vx - s * vy, s * vx + c * vy             # motion direction, world frame
        d = self.clearance(pose, (dxw, dyw))                    # centre -> surface along motion
        edge = d - R_FOOT                                       # footprint edge -> surface
        self.min_clear = min(self.min_clear, edge)
        room = edge - STOP_MARGIN
        allowed = 0.0 if room <= 0.0 else math.sqrt(2.0 * A_BRAKE * room)
        if allowed < speed:
            k = allowed / speed
            vx, vy = vx * k, vy * k
        now_blocked = allowed <= 1e-6
        if now_blocked and self._t_prev is not None:
            self.held_s += t - self._t_prev
        self.blocked = now_blocked
        self._t_prev = t
        return vx, vy, w


# ----------------------------------------------------------------------------- scenarios
def scenarios():
    """'reach' scenarios must still reach their target (false-positive checks); 'stop' scenarios
    must stop short, never touching."""
    return {
        "wall ahead":     dict(world=World([Box(2.0, 0.0, 0.05, 1.0)], "wall_ahead"),
                               task=("park", (3.0, 0.0)), expect="stop"),
        "box on route":   dict(world=World([Box(1.5, 0.0, 0.2, 0.2)], "box_route"),
                               task=("patrol", [(3.0, 0.0), (0.0, 0.0)]), expect="stop"),
        "wall beside":    dict(world=World([Box(1.5, 0.75, 1.5, 0.05)], "wall_beside"),
                               task=("park", (3.0, 0.0)), expect="reach"),
        "gap 1.0 m":      dict(world=World([Box(2.0, 0.85, 0.05, 0.35), Box(2.0, -0.85, 0.05, 0.35)], "gap"),
                               task=("park", (3.0, 0.0)), expect="reach"),
        "leader behind wall": dict(world=World([Box(2.5, 0.0, 0.05, 1.0)], "wall_leader"),
                               task=("follow", dict(path=[(4.0, 0.0)], speed=0.25)), expect="stop"),
    }


def run(name, spec, clearance_factory, seconds=None, view=False):
    world = spec["world"]
    gov = ObstacleGovernor(clearance_factory(world))
    kind, arg = spec["task"]
    if kind == "park":
        ctl = ParkController(arg, governor=gov)
        secs = seconds or 20.0
        marker = arg
    elif kind == "patrol":
        ctl = PatrolController(arg, loops=1, governor=gov)
        secs = seconds or 30.0
        marker = arg[0]
    else:
        leader = Leader(arg["path"], speed=arg["speed"])
        ctl = FollowController(leader, governor=gov)
        secs = seconds or 25.0
        marker = tuple(leader.pos)
    ctl.attach = gov.attach                                     # walk() hands the physics over
    v = G.walk(secs, ctl, view=view, marker=marker, scene=world.scene_path())
    x, y = v["traj"][-1][1], v["traj"][-1][2]
    reached = bool(getattr(ctl, "done", False)) if kind != "follow" else bool(getattr(ctl.inner, "done", False))
    return {"expect": spec["expect"], "reached": reached, "blocked": gov.blocked, "held_s": gov.held_s,
            "contacts": v["obstacle_contact_steps"], "min_edge_cm": gov.min_clear * 100,
            "final_surface_cm": world.nearest_surface(x, y) * 100,
            "torque": v["max_torque"], "fell": v["fell"]}


def passed(s):
    no_contact = s["contacts"] == 0 and not s["fell"] and s["torque"] <= 23.7
    if s["expect"] == "reach":
        return no_contact and s["reached"]
    return no_contact and not s["reached"] and s["blocked"] and s["min_edge_cm"] >= 0.0


def fmt(name, s):
    return (f"  {name:<20} expect {s['expect']:<5} {'reached' if s['reached'] else 'stopped':<8}"
            f" contacts {s['contacts']:>3}  edge-min {s['min_edge_cm']:5.1f} cm  surface-final {s['final_surface_cm']:5.1f} cm"
            f"  held {s['held_s']:4.1f}s  tq {s['torque']:4.1f}" + ("  FELL" if s["fell"] else ""))


def suite(rays=False, view=False) -> int:
    factory = (lambda w: RayClearance()) if rays else (lambda w: TruthClearance(w))
    print(f"\n  obstacle-stop suite   clearance = {'LiDAR rays' if rays else 'ground truth'}"
          f"   footprint {R_FOOT*100:.0f} cm  a_brake {A_BRAKE:.2f} m/s2")
    print("  " + "-" * 110)
    ok = True
    for name, spec in scenarios().items():
        s = run(name, spec, factory, view=view)
        p = passed(s)
        ok &= p
        print(fmt(name, s) + ("" if p else "   FAIL"))
    print("  " + "-" * 110)
    print("  " + ("SUITE PASS" if ok else "SUITE FAIL")
          + "   (stop = never touches, holds short; reach = still gets there; torque <= 23.7)\n")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 obstacle stop")
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--rays", action="store_true", help="LiDAR ray clearance instead of ground truth")
    ap.add_argument("--scenario", choices=list(scenarios()), default="wall ahead")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--seconds", type=float, default=None)
    a = ap.parse_args()
    factory = (lambda w: RayClearance()) if a.rays else (lambda w: TruthClearance(w))
    if a.suite:
        return suite(rays=a.rays, view=a.view)
    secs = a.seconds if (a.seconds or not a.view) else 86400.0
    s = run(a.scenario, scenarios()[a.scenario], factory, seconds=secs, view=a.view)
    print()
    print(fmt(a.scenario, s))
    print()
    return 0 if passed(s) else 1


if __name__ == "__main__":
    raise SystemExit(main())
