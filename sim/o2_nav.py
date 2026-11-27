"""0/2-02 twin - approach-and-park: the first behaviour, and the primitive under follow and patrol.

Given a target (x, y) in the world frame, walk to it and stop inside a tolerance. Decided
2026-08-21 as the first rung because it is the smallest thing that makes the calibration do real
work, and because "a dog that creeps while stopped can never approach-and-park" was the whole
reason zero-command-means-stand exists.

DESIGN, settled before code (Bill's rule: think, then type):

  * Holonomic proportional law. Desired speed toward the target is d / T; desired yaw rate is
    heading_error / T. All three axes go through the measured calibrations in o2_gait.
  * THE PARKING TRAP. A proportional law meets the gait's speed floor (SPEED_MIN = 0.074 m/s):
    below it the deadband holds him, so he would stop SPEED_MIN * T short of the target - 15 cm at
    T = 2. So while outside tolerance he creeps AT the floor. The tolerance is derived from the
    floor, not picked: one gait cycle at minimum speed, SPEED_MIN * period = 0.037 m.
  * Target behind him: turn in place first. Backward walking IS calibrated (Bill, 2026-08-21:
    "we should probably calibrate that") but it is reserved for short corrections - backing out
    of an overshoot - not for long approaches, because its torque ceiling is lower.
  * T is MEASURED by sweep (--sweep), then written into DEFAULT_T with its evidence.
  * Scoring exists before the behaviour does: final error, settle time, overshoot, path ratio.

    uv run --with "mujoco<3.12" --with numpy python o2_nav.py --sweep
    uv run --with "mujoco<3.12" --with numpy python o2_nav.py --suite
    uv run --with "mujoco<3.12" --with numpy python o2_nav.py --target 1.5 0.5 --view
"""
from __future__ import annotations

import argparse
import math

import numpy as np

import o2_gait as G

TOL = G.SPEED_MIN * G.DEFAULTS["period"]          # 0.037 m: one gait cycle at the floor
# T, MEASURED 2026-08-21 by --sweep on 'ahead 1.5 m', re-run under the final gait + RAMP_S=1.5:
#   T=1.0  settle 5.2 s  over 0.0  path x1.10     T=1.5  6.1 s  0.0  x1.12
#   T=2.0  settle 6.9 s  over 0.1  path x1.15     T=3.0  8.4 s  0.6  x1.18
# Criterion stated before the sweep: settle time, with zero overshoot. 1.0 settles fastest with the
# straightest path and zero overshoot, and the full 7-target suite at T=1.0 passes (7/7 parked,
# torque <= 23.2 of 23.7).
DEFAULT_T = 1.0
BACKUP_MAX_M = 0.30                                # backing is for corrections, not approaches
# RAMP_S, MEASURED 2026-08-21 by sweeping the full 7-target suite at T=1.0 (worst torque of 23.7):
#   1.0 s -> 23.5 Nm (0.8% margin)   1.5 s -> 23.2 Nm (2.1% margin)   2.0 s -> 23.5 Nm
# The criterion stated beforehand - "shortest that passes" - picks 1.0. Overridden, explicitly, for
# margin: 1.5 triples the headroom for 0.1 s of settle, and 0.8% on a deterministic sim is a
# regression waiting for the next change. (Bill's rule: no magic constants; this one is measured and
# the override is on the record.)
RAMP_S = 1.5

# CRUISE CAP, shared by every behaviour. Derived in rung 2 (o2_follow) and moved here when rung 3
# reproduced the same failure in plain approach-and-park legs: sustained cruise at the envelope
# ceiling (cmd 0.60, 23.1 Nm steady) plus the small lateral/yaw corrections any closed loop makes
# costs about +1.0 Nm, measured. Forward torque vs command: 0.45 -> 22.4, 0.50 -> 22.9,
# 0.55 -> 23.0, 0.60 -> 23.1. The largest whose steady torque + 1.0 stays under 23.7 is cmd 0.45
# -> 0.332 m/s. Short legs got away with the ceiling (23.2-23.5 transients); patrol's long legs
# measured 25.3 and 26.8 Nm at it.
V_CRUISE = 0.332


class AccelLimiter:
    """Asymmetric acceleration limit on a desired (vx, vy, w) stream: a component's magnitude may
    GROW no faster than the envelope over RAMP_S; shrinking toward zero is free (braking is always
    safe for separation - a symmetric limit was measured to make follow WORSE). Shared by follow
    and avoidance; built for follow (rung 2), generalised when avoidance (rung 5) reproduced the
    same carrot-snap torque (25.7 Nm) on a patrol leg."""

    def __init__(self):
        self.prev = (0.0, 0.0, 0.0)
        self.t_prev = None
        self.accel = (V_CRUISE / RAMP_S, G.LAT_MAX / RAMP_S, G.YAW_MAX / RAMP_S)

    def __call__(self, t, vx, vy, w):
        if self.t_prev is not None:
            h = max(1e-6, t - self.t_prev)
            out = []
            for p_, q, a in zip(self.prev, (vx, vy, w), self.accel):
                if abs(q) <= abs(p_) and (q * p_ >= 0):
                    out.append(q)
                else:
                    out.append(p_ + max(-a * h, min(a * h, q - p_)))
            vx, vy, w = out
        self.prev, self.t_prev = (vx, vy, w), t
        return vx, vy, w


def calibrate_soft(vx, vy, w):
    """Desired -> command, with SOFT FLOORS for lateral and yaw while already walking.
    calibrate_* clamps any nonzero demand UP to the floor command (0.10 lateral, 0.21 yaw); in a
    closed loop that turns a 1-degree heading error into full-floor pulses flipping sign every
    sample at 8 Hz - measured first in follow (23.8 / 30.8 Nm), then again in patrol's long legs
    (25.3 / 26.8 Nm) where the ParkController still used the hard floors. The floor exists because
    the gait cannot START below it; once vx is carrying him, sub-floor corrections are commanded
    proportionally from the fits."""
    walking = abs(vx) >= G.SPEED_MIN
    cx = G.calibrate_vx(vx)[0]
    if walking and 1e-6 < abs(vy) < G.LAT_MIN:
        cy = (vy - G.CAL_Y_B) / G.CAL_Y_A if vy > 0 else (vy - G.CAL_RIGHT_B) / G.CAL_RIGHT_A
    else:
        cy = G.calibrate_vy(vy)[0]
    if walking and 1e-6 < abs(w) < G.YAW_MIN:
        cw = (w - G.CAL_W_B) / G.CAL_W_A if w > 0 else (w - G.CAL_CW_B) / G.CAL_CW_A
    else:
        cw = G.calibrate_vyaw(w)[0]
    return (cx, cy, cw)


class ParkController:
    """cmd(t, pose) -> (vx, vy, vyaw). Desired units in, CALIBRATED commands out, so what
    leaves this object is what the gait actually needs."""

    def __init__(self, target_xy, T=DEFAULT_T, tol=TOL, calibrate=True, allow_backup=True,
                 ramp_s=None, T_yaw=None, governor=None):
        self.target = np.asarray(target_xy, dtype=float)
        self.T = float(T)
        self.T_yaw = float(T if T_yaw is None else T_yaw)   # a holonomic body need not yaw to track
        self.ramp_s = float(RAMP_S if ramp_s is None else ramp_s)
        self._engaged_at = None
        self.governor = governor                      # optional: (t, pose, vx, vy, w) -> (vx, vy, w)
        self.tol = float(tol)
        self.calibrate = calibrate
        self.allow_backup = allow_backup
        self.done = False
        self.parked_at = None
        self.min_d = float("inf")
        self.backed_up = False

    def error(self, pose):
        x, y, yaw = pose
        dx, dy = self.target[0] - x, self.target[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy    # (forward, left) in the body frame

    def __call__(self, t, pose):
        ex, ey = self.error(pose)
        d = math.hypot(ex, ey)
        self.min_d = min(self.min_d, d)
        if d <= self.tol:
            if not self.done:
                self.done, self.parked_at = True, t
            self._engaged_at = None                    # next engage ramps again
            return (0.0, 0.0, 0.0)
        if self.done:                              # parked; hold even if he drifts a hair
            return (0.0, 0.0, 0.0)

        heading = math.atan2(ey, ex)
        w = max(-G.YAW_MAX, min(G.YAW_MAX, heading / self.T_yaw))
        v = max(G.SPEED_MIN, min(G.SPEED_MAX, d / self.T))   # creep at the floor, never below
        # ENGAGE RAMP. The controller asks for full speed from t = 0; the gait's first weight
        # transfer happens ~0.3 s after engage, and the torque it produces scales with the
        # command at that instant. Measured on 'ahead 1.5 m' with the gait's 1 s ramp alone:
        # 24.5 Nm at t = 0.42 s on RL_calf. So the DEMAND ramps over RAMP_S from the moment this
        # controller first moves (and again after every park), which is measured by sweep below.
        if self._engaged_at is None:
            self._engaged_at = t
        ramp = min(1.0, (t - self._engaged_at) / self.ramp_s) if self.ramp_s > 0 else 1.0
        v *= ramp
        v = max(G.SPEED_MIN, v)                        # the floor still applies while ramping
        # yaw ramps too: patrol's out-and-back corridor (a 180-degree turn in place from a parked
        # stop) measured 27.7 Nm with yaw stepping straight to YAW_MAX from rest. "Engage from
        # rest ramps everything" - not just translation. (2026-08-21, found by rung 3.)
        w *= ramp

        if abs(heading) > math.pi / 2:
            # Behind him. Short and roughly straight back -> back up (calibrated, capped).
            # Otherwise turn in place first.
            if self.allow_backup and d <= BACKUP_MAX_M and abs(abs(heading) - math.pi) < 0.35:
                self.backed_up = True
                vx = -max(G.BWD_MIN, min(G.BWD_MAX, d / self.T))
                vy = max(-G.LAT_MAX, min(G.LAT_MAX, v * ey / d))
                w = 0.0
            else:
                vx, vy = 0.0, 0.0
        else:
            vx = max(0.0, v * ex / d)
            vy = max(-G.LAT_MAX, min(G.LAT_MAX, v * ey / d))
            if abs(heading) < 0.05:                # dead ahead: don't chase yaw noise
                w = 0.0

        # THE ENVELOPE IS AN ELLIPSOID, NOT A BOX. Each axis was validated ALONE at its maximum;
        # nothing validated all three maxed at once. The first suite's only failure was a diagonal
        # approach demanding (+0.46, -0.40, -0.79) during ramp-in - full envelope on every axis -
        # which put 29.0 Nm on the rear-left calf, whose foot carries the forward + lateral + yaw
        # sweep combined. Scaling the normalised demand into the unit ball keeps every combination
        # inside what was measured. Diagonal approaches get slower; nothing gets faster.
        # The ellipsoid normalises forward by the EFFECTIVE ceiling, V_CRUISE, not SPEED_MAX.
        # With the cap in place, normalising by SPEED_MAX let a demand at the cap look like 70% of
        # the forward axis, leaving "room" to add yaw and lateral on top - measured 24.2 Nm on
        # patrol's triangle approaching a waypoint at the cap with 0.35-0.48 yaw and 0.1-0.17
        # lateral at once (2026-08-21).
        vx = min(vx, V_CRUISE)                        # cruise cap (see V_CRUISE)
        n = math.sqrt((vx / V_CRUISE) ** 2 + (vy / G.LAT_MAX) ** 2 + (w / G.YAW_MAX) ** 2)
        if n > 1.0:
            vx, vy, w = vx / n, vy / n, w / n
        if self.governor is not None:                 # e.g. obstacle stop, in desired units
            vx, vy, w = self.governor(t, pose, vx, vy, w)
        if not self.calibrate:
            return (vx, vy, w)
        return calibrate_soft(vx, vy, w)


def score(v, ctl, target):
    """Turn a walk() result + controller into the numbers that decide pass/fail."""
    traj = v["traj"]
    tx, ty = target
    d = np.array([math.hypot(tx - x, ty - y) for _, x, y, _ in traj])
    final = float(d[-1])
    path = float(sum(math.hypot(traj[i][1] - traj[i - 1][1], traj[i][2] - traj[i - 1][2])
                     for i in range(1, len(traj))))
    straight = math.hypot(tx - traj[0][1], ty - traj[0][2])
    overshoot = 0.0                                # how far past tolerance AFTER first reaching it
    if ctl.parked_at is not None:
        idx = [i for i, row in enumerate(traj) if row[0] >= ctl.parked_at]
        if idx:
            overshoot = float(max(0.0, d[idx].max() - ctl.tol))
    return {
        "parked": ctl.done, "settle_s": ctl.parked_at, "final_m": final,
        "min_m": float(d.min()), "overshoot_m": overshoot,
        "path_ratio": (path / straight) if straight > 1e-6 else 1.0,
        "backed_up": ctl.backed_up,
        "fell": v["fell"], "torque": v["max_torque"], "elapsed": v["elapsed"],
    }


def approach(target, T=DEFAULT_T, seconds=25.0, view=False, tol=TOL, allow_backup=True):
    ctl = ParkController(target, T=T, tol=tol, allow_backup=allow_backup)
    v = G.walk(seconds, ctl, view=view, marker=target)
    return score(v, ctl, target), ctl


SUITE = [("ahead 1.5 m", (1.5, 0.0)), ("diag left", (1.0, 1.0)), ("diag right", (1.0, -1.0)),
         ("pure left 1.2 m", (0.0, 1.2)), ("behind-left", (-1.0, 0.5)),
         ("just behind 0.2", (-0.2, 0.0)), ("short 0.3 m", (0.3, 0.0))]


TOUR = [o for _, o in SUITE]                       # body-frame offsets, in suite order


class TourController:
    """Park, dwell, re-target - for as long as the window is open. Each leg is the next SUITE
    offset expressed in the frame he is standing in when he parks, so the tour never walks off
    the floor. Built because two spectator runs ended before Bill could look at them."""

    def __init__(self, legs=TOUR, T=DEFAULT_T, dwell=2.0):
        self.legs, self.i, self.T, self.dwell = list(legs), 0, T, dwell
        self.inner, self.parked_t, self.target = None, None, None
        self.done, self.backed_up, self.parked_at, self.tol = False, False, None, TOL
        self.legs_done = []

    def _retarget(self, pose):
        x, y, yaw = pose
        ox, oy = self.legs[self.i % len(self.legs)]
        c, s = math.cos(yaw), math.sin(yaw)
        self.target = (x + c * ox - s * oy, y + s * ox + c * oy)
        self.inner = ParkController(self.target, T=self.T)
        self.parked_t = None
        print(f"   leg {self.i + 1}: {SUITE[self.i % len(SUITE)][0]}  -> ({self.target[0]:+.2f}, {self.target[1]:+.2f})",
              flush=True)
        self.i += 1

    def __call__(self, t, pose):
        if self.inner is None:
            self._retarget(pose)
        cmd = self.inner(t, pose)
        if self.inner.done:
            if self.parked_t is None:
                self.parked_t = t
                ex, ey = self.inner.error(pose)
                self.legs_done.append(math.hypot(ex, ey))
                print(f"      parked, {math.hypot(ex, ey) * 100:.1f} cm from the marker", flush=True)
            elif t - self.parked_t >= self.dwell:
                self._retarget(pose)
        return cmd


def fmt(name, s):
    st = f"{s['settle_s']:5.1f}s" if s["settle_s"] is not None else "  --  "
    return (f"  {name:<16} {'PARK' if s['parked'] else 'MISS':<5} settle {st}  final {s['final_m']*100:5.1f} cm"
            f"  min {s['min_m']*100:5.1f}  over {s['overshoot_m']*100:4.1f}  path x{s['path_ratio']:.2f}"
            f"  tq {s['torque']:4.1f}" + ("  bk" if s["backed_up"] else "   ")
            + ("  FELL" if s["fell"] else ""))


def run_suite(T, seconds, view=False) -> int:
    print(f"\n  approach-and-park suite   T={T}s  tol={TOL*100:.1f} cm")
    print("  " + "-" * 100)
    results = []
    for name, tgt in SUITE:
        s, _ = approach(tgt, T=T, seconds=seconds, view=view)
        results.append(s)
        print(fmt(name, s))
    print("  " + "-" * 100)
    ok = all(s["parked"] and not s["fell"] and s["final_m"] <= 2 * TOL
             and s["torque"] <= 23.7 for s in results)
    n = sum(1 for s in results if s["parked"])
    print(f"  {n}/{len(results)} parked   " + ("SUITE PASS" if ok else "SUITE FAIL") +
          f"   (pass = parked, upright, final <= {2*TOL*100:.1f} cm, torque <= 23.7)\n")
    return 0 if ok else 1


def sweep_T(seconds) -> int:
    print("\n  T sweep on 'ahead 1.5 m' - pick by settle time and overshoot, not by feel")
    print("  " + "-" * 100)
    for T in (1.0, 1.5, 2.0, 3.0):
        s, _ = approach((1.5, 0.0), T=T, seconds=seconds)
        print(fmt(f"T={T}", s))
    print("  " + "-" * 100 + "\n")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 approach-and-park")
    ap.add_argument("--target", type=float, nargs=2, metavar=("X", "Y"))
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--tour", action="store_true", help="park, dwell, re-target, repeat (view)")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--T", type=float, default=DEFAULT_T)
    ap.add_argument("--seconds", type=float, default=25.0)
    a = ap.parse_args()
    if a.sweep:
        return sweep_T(a.seconds)
    if a.suite:
        return run_suite(a.T, a.seconds, view=a.view)
    if a.tour:
        ctl = TourController(T=a.T)
        print()
        print("  tour - close the window to stop")
        print()
        G.walk(a.seconds, ctl, view=True, marker=(0.0, 0.0))
        return 0
    tgt = tuple(a.target) if a.target else (1.5, 0.0)
    s, _ = approach(tgt, T=a.T, seconds=a.seconds, view=a.view)
    print()
    print(fmt(f"target {tgt}", s))
    print()
    return 0 if s["parked"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
