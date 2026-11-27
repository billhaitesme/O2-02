"""0/2-02 twin - FOLLOW: approach-and-park on a moving target (rung 2).

Bill, 2026-08-21: *"i'm particularly interested in the follow mode, considering i dont have the
remote he usually comes with."* So the leader is a point he must keep a standoff behind, not a
joystick. Where that point comes from on the real dog (camera, LiDAR, a beacon) is a later
question; here it is a path the leader walks, and the controller only ever sees the leader's
POSITION - velocity is estimated from successive positions, the way a tracker would give it.

DESIGN, settled before code:

  * Follow point = leader position minus STANDOFF along the leader's heading. Approach-and-park
    to that point, re-targeted every step.
  * STANDOFF is derived, not picked: the dog's nose is 0.340 m ahead of the base origin (the face
    sphere at x=0.293 plus its 0.047 radius, from go2.xml); the leader is a disc of R_LEADER; two
    tolerances of slack. SAFE_MIN = nose + R_LEADER is the distance he must never go inside.
  * FEED-FORWARD. A proportional law alone lags a moving target by v_leader * T - 0.30 m at
    0.3 m/s - which would eat the whole standoff. So the leader's velocity (finite-differenced,
    low-passed) is added to the command. --ff-off measures how much it matters.
  * Re-engage with hysteresis: parked means inside TOL; he sets off again only past 2*TOL,
    so a leader who stops does not make him twitch.
  * Scoring exists before the behaviour: catch-up time, mean and max standoff error after
    catch-up, minimum separation vs SAFE_MIN, whether he lost the leader, torque, fell.

    uv run --with "mujoco<3.12" --with numpy python o2_follow.py --suite
    uv run --with "mujoco<3.12" --with numpy python o2_follow.py --scenario "square 0.15" --view
"""
from __future__ import annotations

import argparse
import math

import numpy as np

import o2_gait as G
from o2_nav import TOL, V_CRUISE, ParkController, calibrate_soft

NOSE_X = 0.340                     # go2.xml: face sphere at x=0.293 + its radius 0.047
R_LEADER = 0.15                    # the leader modelled as a disc (a person's half-depth) - an assumption, stated
STANDOFF = NOSE_X + R_LEADER + 2 * TOL          # 0.564 m base-to-leader
SAFE_MIN = NOSE_X + R_LEADER                    # 0.490 m: nose touching the leader
REENGAGE = 2 * TOL                               # hysteresis: leave "parked" only past this
# Acceleration limit on the controller's own output, applied CONTINUOUSLY - the engage ramp
# already defines the accepted rate (full envelope over RAMP_S); corners are just another
# large command change and get the same treatment. Measured without it: 25-29 Nm at corners
# regardless of T or FF_TAU (12-point grid, 2026-08-21).
from o2_nav import RAMP_S
ACCEL = (G.SPEED_MAX / RAMP_S, G.LAT_MAX / RAMP_S, G.YAW_MAX / RAMP_S)   # per second, desired units
FF_TAU = 0.5                                     # s, velocity low-pass - one gait period (DEFAULTS['period'])
# DYNAMIC STANDOFF. Separation at corners scales with leader speed x the dog's response lag.
# LAG_90 is the controller's OWN response to a leader speed step, MEASURED WITH THE DYNAMIC
# STANDOFF DISABLED (LAG_90 = 0 during the measurement): leader 0 -> 0.25 m/s from a parked
# follow, the dog reaches 50% of the new speed at +0.90 s and 90% at +1.22 s.
# Why it must be measured that way: with the dynamic standoff in the loop, the follow point
# recedes as the leader speeds up, so the measured lag depends on LAG_90 itself - a first figure
# of 1.00 s was taken that way before the ramp-from-rest fix, a second of 1.52 s was taken with
# 1.00 in effect, and with 1.52 in effect the same test gives 2.18 s; it never converges. An
# independent verifier caught the self-reference (2026-08-21). 1.22 s is a property of the
# controller, not of the constant.
# So he holds STANDOFF + v_leader * LAG_90 - 31 cm more at 0.25 m/s - and that slack is what a
# 90-degree corner consumes.
LAG_90 = 1.22
# V_CRUISE now lives in o2_nav (shared by every behaviour; derived in this file's history).
# YAW TIME CONSTANT for follow. A holonomic body need not yaw to track a corner; the yaw
# demand shares the ellipsoid with translation and throttles it. Swept on the 0.25 m/s square:
#   T_yaw 1.0 -> mean 12.8 cm, max lag 55 cm;  2.0 -> 12.3 / 52;  3.0 -> 12.1 / 55;  5.0 -> 11.5 / 31
# A weak lever for the mean, but it halves the worst corner lag at no torque or separation
# cost. Follow only - approach-and-park keeps T_yaw = T.
T_YAW = 5.0


class Leader:
    """A point walking a polyline at constant speed, with optional pauses. Body-frame start:
    the path is given relative to the dog's initial pose (x forward, y left)."""

    def __init__(self, path, speed=0.25, start=(1.2, 0.0), pauses=()):
        self.pts = [np.array(start, dtype=float)] + [np.array(start, dtype=float) + np.array(p, dtype=float) for p in path]
        self.speed = float(speed)
        self.pauses = dict(pauses)                   # vertex index -> seconds to stand still
        self.pos = self.pts[0].copy()
        self.heading = 0.0
        self.finished = False
        self._seg, self._s, self._pause_left = 0, 0.0, self.pauses.get(0, 0.0)

    def step(self, dt):
        if self.finished or self._seg >= len(self.pts) - 1:
            self.finished = True
            return
        if self._pause_left > 0:
            self._pause_left -= dt
            return
        a, b = self.pts[self._seg], self.pts[self._seg + 1]
        seg = b - a
        L = float(np.linalg.norm(seg))
        self._s += self.speed * dt
        if L > 1e-9:
            self.heading = math.atan2(seg[1], seg[0])
        if self._s >= L:
            self.pos = b.copy()
            self._seg += 1
            self._s = 0.0
            self._pause_left = self.pauses.get(self._seg, 0.0)
        else:
            self.pos = a + seg * (self._s / L)


class FollowController:
    """Sees only the leader's position each step. Everything else is estimated here."""

    def __init__(self, leader, T=None, feedforward=True, standoff=STANDOFF, dt=0.002, T_yaw=None,
                 governor=None):
        self.leader = leader
        self.standoff = standoff
        self.ff = feedforward
        self.dt = dt
        # calibrate=False: the inner controller returns DESIRED velocities; feed-forward is
        # added in those units and the sum is calibrated once, below.
        kw = {}
        if T is not None:
            kw["T"] = T
        kw["T_yaw"] = T_YAW if T_yaw is None else T_yaw
        self.inner = ParkController(leader.pos.copy(), calibrate=False, **kw)
        self.target = tuple(leader.pos)               # the marker follows the LEADER
        self._prev_pos, self._prev_t = None, None
        self.vel = np.zeros(2)                        # low-passed leader velocity estimate
        self.done, self.backed_up, self.parked_at, self.tol = False, False, None, TOL
        self.log = []                                 # (t, separation, error vs the standoff being held)
        self.standoff_now = standoff
        self._out_prev, self._t_prev_out = (0.0, 0.0, 0.0), None
        self._moving_since = None                    # ramps any start from rest
        self.governor = governor

    def _estimate_velocity(self, t, pos):
        if self._prev_pos is not None and t > self._prev_t:
            raw = (pos - self._prev_pos) / (t - self._prev_t)
            a = (t - self._prev_t) / FF_TAU
            self.vel = self.vel + min(1.0, a) * (raw - self.vel)
        self._prev_pos, self._prev_t = pos.copy(), t

    def __call__(self, t, pose):
        self.leader.step(self.dt)
        lp = self.leader.pos
        self._estimate_velocity(t, lp)
        self.target = tuple(lp)
        # FOLLOW POINT on the dog->leader line, STANDOFF short of the leader. The first version
        # put it behind the leader along the leader's heading, which jumps 90 degrees at a
        # corner - a 0.56 m sideways target jump in one step. Measured: corner-cutting to 36 cm
        # separation (safe-min 49) on the L-turn and 24-26 Nm. On the line from the dog it is
        # continuous whatever the leader does.
        sp = float(np.linalg.norm(self.vel))        # leader speed estimate
        d = lp - np.array(pose[:2])
        n = float(np.linalg.norm(d))
        toward = d / n if n > 1e-6 else np.array([1.0, 0.0])
        standoff = self.standoff + sp * LAG_90       # dynamic: grows with the leader's speed
        self.standoff_now = standoff
        fp = lp - toward * standoff
        self.inner.target = fp
        ex, ey = self.inner.error(pose)
        moving_leader = sp > 0.02
        if moving_leader:
            # NEVER PARK BEHIND A MOVING LEADER. Measured: the 28.0 Nm peak on 'straight 0.35'
            # and the 24.3 on 'stop-and-go' were both at cmd (0,0,0) - the instant he caught
            # up, declared "parked", and stopped dead while the leader walked on, then
            # re-engaged 7 cm later: stop-go-stop-go. Arriving at the follow point of a moving
            # leader means MATCH VELOCITY, not stop. Parking is for a stationary leader only.
            self.inner.done = False
        elif self.inner.done and math.hypot(ex, ey) > REENGAGE:   # stationary: hysteresis
            self.inner.done = False
        vx, vy, w = self.inner(t, pose)              # desired units, already ramped
        if self.ff and moving_leader:
            # Feed-forward under the SAME engage ramp as the proportional part, and the ellipsoid
            # applied to the SUM - the first version added it after both, so combined demand left
            # the validated envelope (torque 24-26 Nm).
            ramp = 1.0
            if self.inner._engaged_at is not None and self.inner.ramp_s > 0:
                ramp = min(1.0, (t - self.inner._engaged_at) / self.inner.ramp_s)
            yaw = pose[2]
            c, s = math.cos(yaw), math.sin(yaw)
            fbx = c * self.vel[0] + s * self.vel[1]       # leader velocity, body frame
            fby = -s * self.vel[0] + c * self.vel[1]
            # Velocity-matching only makes sense when roughly ALIGNED with the leader's motion.
            # Measured at a square corner: ff asked for (-0.23 fwd, +0.72 yaw) - backing up
            # while spinning - 27.3 Nm. So ff fades with the cosine of the misalignment and
            # never asks for reverse; the proportional term turns him, then ff resumes.
            align = max(0.0, fbx / sp)                   # cos(angle), clipped at 0
            vx += ramp * align * max(0.0, fbx)
            vy += ramp * align * fby
            nrm = math.sqrt((vx / V_CRUISE) ** 2 + (vy / G.LAT_MAX) ** 2 + (w / G.YAW_MAX) ** 2)   # effective ceiling
            if nrm > 1.0:
                vx, vy, w = vx / nrm, vy / nrm, w / nrm
        vx = min(vx, V_CRUISE)                        # cruise cap (see V_CRUISE)
        # RAMP FROM REST, on the whole output. The inner controller ramps its proportional part
        # at engage, but feed-forward bypassed it: when a stopped leader resumed, ff stepped the
        # parked dog into motion with no ramp at all - measured 27.5 Nm at t=10.46 s on
        # 'stop-and-go', the instant the leader set off again. Any start from rest ramps over
        # RAMP_S, whatever the source of the demand.
        at_rest = abs(vx) < 1e-6 and abs(vy) < 1e-6 and abs(w) < 1e-6
        if at_rest:
            self._moving_since = None
        else:
            if self._moving_since is None:
                self._moving_since = t
            r = min(1.0, (t - self._moving_since) / RAMP_S) if RAMP_S > 0 else 1.0
            vx, vy, w = vx * r, vy * r, w * r
        # Continuous acceleration limit (desired units), ASYMMETRIC: it limits how fast a
        # component's magnitude may GROW; any change that shrinks it toward zero passes
        # unlimited. A symmetric limit was measured to make separation WORSE (square min-sep
        # 22.8 cm vs 44 before) because it throttled braking when the leader stopped or turned.
        # Braking toward zero is always safe for separation, so it is never limited.
        if self._t_prev_out is not None:
            h = max(1e-6, t - self._t_prev_out)
            out = []
            for p, q, a in zip(self._out_prev, (vx, vy, w), ACCEL):
                if abs(q) <= abs(p) and (q * p >= 0):      # shrinking toward zero: free
                    out.append(q)
                else:
                    out.append(p + max(-a * h, min(a * h, q - p)))
            vx, vy, w = out
        self._out_prev, self._t_prev_out = (vx, vy, w), t
        if self.governor is not None:
            vx, vy, w = self.governor(t, pose, vx, vy, w)
        cmd = calibrate_soft(vx, vy, w)       # soft floors: shared, in o2_nav
        sep = float(np.linalg.norm(lp - np.array(pose[:2])))
        self.log.append((t, sep, sep - self.standoff_now))
        return cmd


# ----------------------------------------------------------------------------- scoring
def score(v, ctl):
    log = np.array(ctl.log)                       # t, separation, error
    t, sep, err = log[:, 0], log[:, 1], log[:, 2]
    # catch-up: first time the standoff error is inside 2*TOL and stays there for a full period
    caught = None
    for i in range(len(t)):
        if abs(err[i]) <= REENGAGE:
            j = i
            while j < len(t) and t[j] - t[i] < G.DEFAULTS["period"]:
                j += 1
            if j < len(t) and np.all(np.abs(err[i:j]) <= 2 * REENGAGE):
                caught = float(t[i])
                break
    after = err[t >= caught] if caught is not None else err
    return {
        "caught_s": caught,
        "mean_err_cm": float(np.mean(np.abs(after)) * 100),
        "max_err_cm": float(np.max(np.abs(after)) * 100),
        "min_sep_cm": float(np.min(sep) * 100),
        "final_err_cm": float(err[-1] * 100),
        "lost": bool(np.max(sep) > 3.0 * STANDOFF),
        "torque": v["max_torque"], "fell": v["fell"], "elapsed": v["elapsed"],
    }


def fmt(name, s):
    c = f"{s['caught_s']:5.1f}s" if s["caught_s"] is not None else "  --  "
    return (f"  {name:<22} caught {c}  mean {s['mean_err_cm']:4.1f} cm  max {s['max_err_cm']:5.1f}"
            f"  minsep {s['min_sep_cm']:5.1f}  final {s['final_err_cm']:+5.1f}  tq {s['torque']:4.1f}"
            + ("  LOST" if s["lost"] else "") + ("  FELL" if s["fell"] else ""))


def passed(s):
    return (s["caught_s"] is not None and not s["lost"] and not s["fell"]
            and s["min_sep_cm"] >= SAFE_MIN * 100 and s["torque"] <= 23.7
            and s["mean_err_cm"] <= 2 * TOL * 100)


# ----------------------------------------------------------------------------- scenarios
def scenarios():
    # speed headroom = V_CRUISE - leader speed. Corners cost distance that only headroom wins
    # back; the 0.25 square (0.08 m/s headroom) is kept as a STRESS case and reported, not
    # required to pass. The 0.15 square (0.18 m/s headroom) is the pass-required corner case.
    return {
        "straight 0.25":   dict(path=[(4.0, 0.0)], speed=0.25),
        "straight 0.35":   dict(path=[(4.0, 0.0)], speed=0.35),       # above V_CRUISE: expected to fall behind
        "L-turn left":     dict(path=[(2.0, 0.0), (2.0, 2.0)], speed=0.25),
        "square 0.15":     dict(path=[(2.0, 0.0), (2.0, -2.0), (0.0, -2.0), (0.0, 0.0)], speed=0.15),
        "square 0.25":     dict(path=[(2.0, 0.0), (2.0, -2.0), (0.0, -2.0), (0.0, 0.0)], speed=0.25, stress=True),
        "stop-and-go":     dict(path=[(1.5, 0.0), (3.0, 0.0)], speed=0.25, pauses={1: 4.0}),
        "leader too fast": dict(path=[(6.0, 0.0)], speed=0.60),     # above his ceiling: expected to fall behind
    }


def path_seconds(spec, settle=6.0):
    """Run length derived from the scenario: time for the leader to walk its path (plus pauses),
    plus a settle window - the square is 8 m at 0.25 m/s = 32 s, and a fixed 30 s run was
    scoring him mid-leg (+38 cm 'final error' that was just an unfinished leg)."""
    pts = [np.zeros(2)] + [np.array(q, dtype=float) for q in spec["path"]]
    L = sum(float(np.linalg.norm(pts[i] - pts[i - 1])) for i in range(1, len(pts)))
    return L / spec["speed"] + sum(spec.get("pauses", {}).values()) + settle


def run(name, spec, seconds=None, feedforward=True, view=False, T=None, T_yaw=None):
    if seconds is None:
        seconds = path_seconds(spec)
    leader = Leader(spec["path"], speed=spec["speed"], pauses=spec.get("pauses", {}))
    ctl = FollowController(leader, T=T, feedforward=feedforward, T_yaw=T_yaw)
    v = G.walk(seconds, ctl, view=view, marker=tuple(leader.pos))
    s = score(v, ctl)
    return s, ctl


def suite(seconds=None, feedforward=True, view=False) -> int:
    print(f"\n  follow suite   standoff {STANDOFF*100:.1f} cm  safe-min {SAFE_MIN*100:.1f} cm  "
          f"feed-forward {'ON' if feedforward else 'OFF'}")
    print("  " + "-" * 104)
    ok = True
    for name, spec in scenarios().items():
        s, _ = run(name, spec, seconds=seconds, feedforward=feedforward, view=view)
        p = passed(s)
        above_cap = spec["speed"] > V_CRUISE
        stress = spec.get("stress", False)
        ok &= p or above_cap or stress
        tag = ("   (expected: above cruise cap)" if above_cap else
               (f"   (stress: {V_CRUISE - spec['speed']:.2f} m/s headroom; reported, not required)" if stress else
                ("" if p else "   FAIL")))
        print(fmt(name, s) + tag)
    print("  " + "-" * 104)
    print("  " + ("SUITE PASS" if ok else "SUITE FAIL") +
          f"   (pass = caught, never lost, upright, min separation >= {SAFE_MIN*100:.0f} cm, "
          f"mean error <= {2*TOL*100:.1f} cm, torque <= 23.7)\n")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 follow")
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--scenario", choices=list(scenarios()))
    ap.add_argument("--ff-off", action="store_true", help="disable feed-forward (to measure its value)")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--seconds", type=float, default=None, help="default: derived from the path")
    a = ap.parse_args()
    if a.suite:
        return suite(a.seconds, feedforward=not a.ff_off, view=a.view)
    name = a.scenario or "square 0.15"
    secs = a.seconds if (a.seconds or not a.view) else 86400.0   # a viewer holds until closed
    s, _ = run(name, scenarios()[name], seconds=secs, feedforward=not a.ff_off, view=a.view)
    print(); print(fmt(name, s)); print()
    return 0 if passed(s) else 1


if __name__ == "__main__":
    raise SystemExit(main())
