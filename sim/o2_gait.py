"""0/2-02 twin - leg IK and a trot, driven by the same (vx, vy, vyaw) the real dog takes.

WHY SCRIPTED AND NOT A LEARNED POLICY (verified 2026-08-21, not assumed):
  * unitree_rl_gym ships pretrained policies for g1, h1, h1_2 - and NOT go2.
  * mujoco_playground has no go2 at all.
  * unitree_rl_mjlab has a go2 deploy config but no exported go2 policy.
So there is nothing off-the-shelf to run. Training one is Track C, which is the wrong trade for
this dog: the real Go2 already walks better than anything we would train, via a closed-source
sport-mode controller we never replace. The twin only has to translate believably so that
navigation, follow, patrol and the IX-D gating can be built on top - and the command interface
above the gait is then identical sim-to-real.

Every geometric constant comes from go2.xml. Nothing here is a guessed number, and the three
parameters that CANNOT be derived (period, duty, lift) are measured, not asserted - see --walk.
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

from o2_mujoco import (HIP_XY, L_CALF, L_THIGH, LEGS, LIM_ABDUCT, LIM_KNEE, NOMINAL_Z,
                       R_FOOT, SCENE, Y_ABDUCT, load, track)

# Left legs have their thigh pivot at +Y from the hip, right legs at -Y.
SIDE = {"FL": +1.0, "FR": -1.0, "RL": +1.0, "RR": -1.0}

# The foot sphere is at (-0.002, 0, -0.213) in the calf frame - 2 mm BEHIND the calf axis,
# not on it. Modelling the calf as a plain 0.213 link left a constant 2.0000 mm round-trip
# error (identical at median, p95 and worst - the signature of unmodelled geometry rather
# than a math bug). So the real second link is the hypotenuse, tilted by FOOT_TILT from the
# calf axis; that same angle is the 0.0094 rad the home-pose knee was off by.
FOOT_DX = -0.002
L_CALF_EFF = float(np.hypot(FOOT_DX, L_CALF))
FOOT_TILT = float(np.arctan2(-FOOT_DX, L_CALF))


def leg_ik(px, py, pz, side):
    """Foot target in the HIP frame (x fwd, y left, z up; pz is negative below the hip)
    -> (abduction, hip_pitch, knee). Raises ValueError if the target is out of reach."""
    # 1) Abduction about x. The thigh pivot sits `side*Y_ABDUCT` out from the hip, so the
    #    foot's y-z projection must clear that offset.
    dyz = np.hypot(py, pz)
    if dyz < abs(Y_ABDUCT):
        raise ValueError(f"target inside the abduction offset (dyz={dyz:.4f})")
    lyz = np.sqrt(dyz * dyz - Y_ABDUCT * Y_ABDUCT)       # in-plane distance, offset removed
    abd = np.arctan2(py, -pz) - np.arctan2(side * Y_ABDUCT, lyz)

    # 2) Sagittal 2-link IK on the plane the abduction just aligned.
    reach = np.hypot(lyz, px)
    lim = L_THIGH + L_CALF_EFF
    if reach > lim * 0.999:
        raise ValueError(f"out of reach: {reach:.4f} > {lim:.4f}")
    cos_knee = ((reach * reach - L_THIGH ** 2 - L_CALF_EFF ** 2)
                / (2 * L_THIGH * L_CALF_EFF))
    knee_eff = -np.arccos(np.clip(cos_knee, -1.0, 1.0))    # negative: the knee folds one way
    knee = knee_eff - FOOT_TILT                            # back out the foot's own tilt
    # hip pitch. NEGATED: the model's thigh joint spins about +y (jnt_axis [0,1,0]), so a
    # positive angle swings the foot backward, opposite to the atan2 convention below.
    # Diagnosed 2026-08-21 against the home pose - IK returned -0.9 where the keyframe says
    # +0.9, with abduction and knee already correct, which isolated it to this one sign.
    hip = -(np.arctan2(px, lyz) - np.arctan2(L_CALF_EFF * np.sin(-knee_eff),
                                             L_THIGH + L_CALF_EFF * np.cos(-knee_eff)))
    return float(abd), float(hip), float(knee)


def foot_geom_ids(model):
    """The model's own foot geoms - ground truth for verifying IK. Found by radius, since
    they are declared with `class="foot"` and no name."""
    ids = {}
    for leg in LEGS:
        calf = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_calf")
        for g in range(model.ngeom):
            if model.geom_bodyid[g] == calf and abs(model.geom_size[g][0] - R_FOOT) < 1e-6:
                ids[leg] = g
                break
    return ids


def ik_check(n=400, seed=0) -> int:
    """Round-trip IK against MuJoCo's own kinematics. If this fails, nothing above it matters.

    Method: pick reachable foot targets in each hip frame, solve IK, write those joint angles
    into qpos, let MuJoCo do forward kinematics, then read the model's actual foot geom
    position back. Using the model as ground truth means there is no second FK of mine to also
    get wrong.
    """
    model, data = load()
    feet = foot_geom_ids(model)
    if len(feet) != 4:
        print(f"  could not find all four foot geoms (found {len(feet)})")
        return 1
    rng = np.random.default_rng(seed)
    qadr = {leg: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_hip_joint")]
            for leg in LEGS}
    hip_body = {leg: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_hip") for leg in LEGS}

    errs, oor = [], 0
    for _ in range(n):
        # float the base clear of the floor so nothing is in contact during the FK read
        data.qpos[:] = 0
        data.qpos[2] = 1.0
        data.qpos[3] = 1.0
        targets = {}
        for leg in LEGS:
            px = rng.uniform(-0.12, 0.12)
            py = SIDE[leg] * rng.uniform(0.06, 0.14)
            pz = rng.uniform(-0.34, -0.18)
            try:
                abd, hip, knee = leg_ik(px, py, pz, SIDE[leg])
            except ValueError:
                oor += 1
                continue
            a = qadr[leg]
            data.qpos[a:a + 3] = (abd, hip, knee)
            targets[leg] = np.array([px, py, pz])
        mujoco.mj_forward(model, data)
        for leg, tgt in targets.items():
            hip_pos = data.xpos[hip_body[leg]]
            got = data.geom_xpos[feet[leg]] - hip_pos      # base is unrotated, so this is the hip frame
            errs.append(float(np.linalg.norm(got - tgt)))

    errs = np.array(errs)
    p50, p95, worst = np.percentile(errs, 50), np.percentile(errs, 95), errs.max()
    ok = worst < 1e-3
    print()
    print("  IK round-trip against MuJoCo's own kinematics")
    print("  ---------------------------------------------")
    print(f"    samples          {len(errs)}   ({oor} rejected as out of reach)")
    print(f"    median error     {p50*1000:8.4f} mm")
    print(f"    p95 error        {p95*1000:8.4f} mm")
    print(f"    worst error      {worst*1000:8.4f} mm   (must be < 1.000)")
    print("  ---------------------------------------------")
    print(f"    {'PASS' if ok else 'FAIL - do not build a gait on this'}")
    print()
    return 0 if ok else 1


# --------------------------------------------------------------------------- the trot
# Trot: diagonal pairs move together. FL+RR at phase 0, FR+RL half a cycle later.
PHASE = {"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}

# Starting values, NOT claims. Each has a basis; each is then measured by --walk.
#   period  a dog-sized quadruped trots near 2 Hz -> 0.5 s
#   duty    a trot spends slightly over half the cycle in stance -> 0.55
#   lift    must clear the 0.022 m foot sphere with margin -> 0.05 (>2x)
#   height  the model's own home keyframe base height, 0.27
# MEASURED 2026-08-21, not asserted. Chosen by sweep against forward tracking, foot clearance,
# and the 23.7 Nm motor limit:
#   kp 60 walked BACKWARD (-19%); 120 -> +27%; 200 -> +55%. Stiffness dominates because a
#     0.2 s swing outruns a soft PD - the foot was measured lagging its command by 14.9 mm.
#   lift 0.05 left clearance at -6 mm (dragging); 0.11 gives +4.7 mm steady-state (re-measured
#     after the phase-accumulator fix; the first figure, 6.9, was pre-fix).
#   duty 0.5 at lift 0.11 spiked torque to 34.8 Nm, over the limit; 0.6 holds it at 19.8.
DEFAULTS = {"period": 0.5, "duty": 0.6, "lift": 0.11, "height": 0.26}
KP, KD = 200.0, 9.0


# Velocity calibration, MEASURED against the CURRENT gait (re-fitted 2026-08-21 after the
# phase-accumulator fix; the first fit was taken on the pre-fix gait and an independent verifier
# found the yaw row stale at -6.5%). Four points per axis, 5 s runs, linear fit:
#     forward: actual = 0.884 * cmd - 0.063   (R2 0.999, cmd 0.15..0.60 m/s)
#     lateral: actual = 0.852 * cmd - 0.019   (R2 1.000, cmd 0.10..0.40 m/s)
#     yaw:     actual = 0.646 * cmd - 0.045   (R2 0.999, cmd 0.20..0.80 rad/s)
# The shortfall is affine, not a constant ratio - a fixed slip/breakaway loss - which is why a
# naive ratio drifted 0.50 -> 0.79 across the forward range. Same shape as Gary's ODOM_M
# regression. Inverting lets a caller ask for a real m/s and get it.
# RULE: any change to the gait, the controller gains, or the deadband invalidates ALL THREE rows.
# Re-run scripts/refit (the snippet in sim/README.md) and paste the new numbers here.
# VALID ONLY over the measured band; do not extrapolate to zero.
CAL_A, CAL_B = 0.884, -0.063
SPEED_MIN, SPEED_MAX = 0.074, 0.471      # achievable m/s at cmd 0.15 and 0.60
CAL_Y_A, CAL_Y_B = 0.852, -0.019
LAT_MIN, LAT_MAX = 0.067, 0.323
CAL_W_A, CAL_W_B = 0.646, -0.045
YAW_MIN, YAW_MAX = 0.091, 0.477

# NEGATIVE DIRECTIONS, MEASURED 2026-08-21 (Bill: "we should probably calibrate that"). Symmetry
# had been ASSUMED for all three; it held for two and was WRONG for the third:
#   right strafe  actual = 0.852*cmd + 0.019  (R2 1.000)  - exact mirror of left
#   clockwise     actual = 0.655*cmd + 0.043  (R2 1.000)  - near mirror of ccw (0.646/-0.045)
#   BACKWARD      actual = 0.858*cmd -0.020  (R2 0.9998, 8 points, cmd -0.074..-0.45)
#     - a different slope from forward's 0.884, and the offset FLIPS sign: the gait's intrinsic
#       backward drift (the deadband finding) adds to reverse commands and subtracts from forward.
#     - TORQUE CEILING: 22.8 Nm at cmd -0.45 (0.405 m/s), 26.3 at -0.55 - over the 23.7 limit.
#       So BWD_MAX is set by the motor limit, not by mirroring forward's 0.471. The fit above
#       deliberately excludes the over-limit points.
#     - floor 0.081 m/s at the deadband edge (cmd -0.074): near 1:1 at low speed, so
#       tolerance-sized corrections (3.7 cm) are feasible in reverse.
# Largest COMMANDS driven in the calibration sweeps (fwd 0.60, lat 0.40, yaw 0.80; backward 0.45,
# right 0.40, cw 0.80). The slew limiter in walk() uses these per second, so it cannot bind on a
# fixed in-band command's 1 s ramp-in.
CMD_SLEW = (0.60, 0.40, 0.80)

CAL_BWD_A, CAL_BWD_B = 0.858, -0.020
# BWD_MIN was 0.081 (the measured speed at cmd -0.074). Inverting the fit, 0.081 -> cmd -0.071,
# which is BELOW the engage deadband (0.074): a pure backward creep at the floor never started. It
# only ever worked because the hard lateral floor injected a spurious 0.14 lateral command that
# tripped the "moving" check; the soft floors removed that and approach-and-park's back-up case
# stalled 4 cm out (2026-08-21). The floor must map to a command the gait engages on:
# cmd -0.0746 -> 0.858*0.0746 + 0.020 = 0.084 m/s.
BWD_MIN, BWD_MAX = 0.084, 0.405
CAL_RIGHT_A, CAL_RIGHT_B = 0.852, 0.019
CAL_CW_A, CAL_CW_B = 0.655, 0.043

# ZERO COMMAND MUST MEAN STAND, NOT TROT-IN-PLACE. Measured: cycling the gait at zero command
# drifts him backward at ~0.04 m/s (-0.184 m over 5 s, -0.364 m over 10 s - dead linear). That
# is the residual of the swing-phase tracking lag (+10.1 mm in x at mid-swing) and it is the
# same bias that shows up as the negative offset in all three fits above. A dog that creeps
# while "stopped" can never approach-and-park, so below the walking floor he holds the stance
# instead of stepping. The threshold is SPEED_MIN - the slowest he can actually walk - not a
# number picked for feel.
DEADBAND = SPEED_MIN


def _cal1(d, a, b, lo, hi, unit):
    """One direction: clamp |desired| to the measured envelope, invert the fit."""
    note = ""
    if d < lo:
        note, d = f"below the floor ({lo} {unit}); clamped", lo
    elif d > hi:
        note, d = f"above the ceiling ({hi} {unit}); clamped", hi
    return (d - b) / a, note


def calibrate_vx(desired):
    """Desired ground speed (m/s, sign = direction) -> command. Forward and backward are
    DIFFERENT fits with different envelopes; backward's ceiling is the motor limit."""
    if abs(desired) < 1e-6:
        return 0.0, ""
    if desired > 0:
        return _cal1(desired, CAL_A, CAL_B, SPEED_MIN, SPEED_MAX, "m/s")
    # backward: the fit is in signed units (negative cmd -> negative actual)
    d = max(BWD_MIN, min(BWD_MAX, -desired))
    note = "" if BWD_MIN <= -desired <= BWD_MAX else f"backward clamped to {BWD_MIN}..{BWD_MAX} m/s"
    return (-d - CAL_BWD_B) / CAL_BWD_A, note


def calibrate_vy(desired):
    """Desired lateral speed (m/s, +left) -> command. Left and right fits are mirrors."""
    if abs(desired) < 1e-6:
        return 0.0, ""
    if desired > 0:
        return _cal1(desired, CAL_Y_A, CAL_Y_B, LAT_MIN, LAT_MAX, "m/s")
    d = max(LAT_MIN, min(LAT_MAX, -desired))
    return (-d - CAL_RIGHT_B) / CAL_RIGHT_A, ""


def calibrate_vyaw(desired):
    """Desired yaw rate (rad/s, +ccw) -> command. ccw and cw have their own fits."""
    if abs(desired) < 1e-6:
        return 0.0, ""
    if desired > 0:
        return _cal1(desired, CAL_W_A, CAL_W_B, YAW_MIN, YAW_MAX, "rad/s")
    d = max(YAW_MIN, min(YAW_MAX, -desired))
    return (-d - CAL_CW_B) / CAL_CW_A, ""


def foot_target(leg, phase, cmd, p):
    """Foot position in the hip frame for one leg at a given cycle phase (0..1)."""
    vx, vy, vyaw = cmd
    rx, ry = HIP_XY[leg]
    # Foot velocity relative to the body is the negative of the body's motion at that hip,
    # including the yaw term w x r.
    fx = -(vx - vyaw * ry)
    fy = -(vy + vyaw * rx)
    t_stance = p["period"] * p["duty"]
    sx, sy = fx * t_stance, fy * t_stance          # full stance travel; step length is derived
    y0 = SIDE[leg] * Y_ABDUCT                       # neutral foot y: straight below the thigh pivot

    # STANCE sweeps the foot FRONT -> BACK, which is what drives the body forward. The first
    # version had stance and swing swapped and he walked backwards at -25% tracking.
    # With fx = -vx, p(u) = fx*T*(u - 0.5) starts at +|s|/2 (front) and ends at -|s|/2 (back).
    if phase < p["duty"]:
        u = phase / p["duty"]                       # 0 -> 1
        return (sx * (u - 0.5), y0 + sy * (u - 0.5), -p["height"])
    u = (phase - p["duty"]) / (1.0 - p["duty"])     # SWING returns it back -> front, lifted
    z = -p["height"] + p["lift"] * np.sin(np.pi * u)
    return (sx * (0.5 - u), y0 + sy * (0.5 - u), z)



class TrotGait:
    """The trot's control law, separated from the simulator so the DDS body can run the SAME law
    over the real robot's wire protocol (rung 6). walk() delegates to it; the fixed-command
    results must be byte-identical before and after this extraction (verified 2026-08-22).

    step(t, raw_cmd) -> target joint angles (12, twin order FL,FR,RL,RR x hip,thigh,calf).
    Owns: the 1 s ramp-in, the slew limiter, the deadband, the integer-phase disengage, the
    rear-leg pair selection, the phase accumulator, and the IK."""

    def __init__(self, p=None):
        self.p = {**DEFAULTS, **(p or {})}
        self.c_prev = (0.0, 0.0, 0.0)
        self.phase_acc = 0.0
        self.was_cycling = False
        self.phase_map = dict(PHASE)
        self.last_phases = {leg: 0.0 for leg in LEGS}
        self.cycling = False
        self.ik_fail = 0
        self.c = (0.0, 0.0, 0.0)

    def step(self, t, raw, dt, hold_q=None):
        p = self.p
        ramp = min(1.0, t / 1.0)                    # 1 s ramp-in so he does not lurch
        want = tuple(v * ramp for v in raw)
        lim = (CMD_SLEW[0] * dt, CMD_SLEW[1] * dt, CMD_SLEW[2] * dt)
        c = tuple(prev + max(-l, min(l, w - prev)) for prev, w, l in zip(self.c_prev, want, lim))
        self.c_prev = c
        self.c = c
        moving = (abs(c[0]) >= DEADBAND or abs(c[1]) >= DEADBAND or abs(c[2]) >= YAW_MIN)
        frac = self.phase_acc % 1.0
        mid_cycle = frac > 1e-9
        cycling = moving or mid_cycle
        if moving and not self.was_cycling:
            def sweep(leg):
                rx, ry = HIP_XY[leg]
                return math.hypot(c[0] - c[2] * ry, c[1] + c[2] * rx)
            if sweep("RL") > sweep("RR") + 1e-9:
                self.phase_map = {"FL": 0.5, "RR": 0.5, "FR": 0.0, "RL": 0.0}
            else:
                self.phase_map = dict(PHASE)
        self.was_cycling = cycling
        if cycling:
            nxt = self.phase_acc + dt / p["period"]
            if not moving and int(nxt) > int(self.phase_acc):
                nxt = float(int(nxt))
            self.phase_acc = nxt
        self.cycling = cycling
        target_q = np.zeros(12)
        for k, leg in enumerate(LEGS):
            ph = (self.phase_acc + self.phase_map[leg]) % 1.0 if cycling else 0.0
            self.last_phases[leg] = ph
            px, py, pz = foot_target(leg, ph, c, p)
            try:
                target_q[3 * k:3 * k + 3] = leg_ik(px, py, pz, SIDE[leg])
            except ValueError:
                self.ik_fail += 1
                if hold_q is not None:
                    target_q[3 * k:3 * k + 3] = hold_q[3 * k:3 * k + 3]
        return target_q

_NO_ABORT = threading.Event()      # never set; see Session.idle


def _saturation(model, peak_per_joint):
    """Which actuators exceeded THEIR OWN limit, and by how much (1.0 = exactly at it).

    A flat "over 23.7 Nm" test was wrong: go2.xml gives hips and thighs 23.7 but KNEES 45.43, so
    a 25 Nm knee is legal and was being reported as a violation - including in Bill's probe runs.
    Judged per actuator now, against the model's own ctrlrange.
    """
    out = {}
    for i in range(min(12, model.nu)):
        lim = float(model.actuator_ctrlrange[i][1])
        peak = float(peak_per_joint[i])
        if lim > 0 and peak > lim:
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or f"act{i}"
            out[name] = round(peak / lim, 2)
    return out


class Session:
    """A dog that PERSISTS between commands: one model, one data, one window.

    A scored run is a fresh world every time, which is what `walk()` does by default and what
    every suite depends on. An interactive session is the opposite: he is a dog standing in a
    room, and the second command must start from wherever the first one left him - with the
    same window still open. Hand one of these to `walk(session=...)` and it reuses the physics
    and the viewer instead of building new ones and resetting him to the origin.
    """

    def __init__(self, scene=None, view=False, p=None):
        self.model, self.data = load(scene)
        # Set to interrupt a motion mid-stride. STOP has to be able to reach INTO a running
        # walk() - clearing a queue only affects commands that have not started yet.
        self.abort = threading.Event()
        self.viewer = None
        self.marker_geom = None
        if view:
            import mujoco.viewer as _mjv          # aliased: see the note in walk()
            self.viewer = _mjv.launch_passive(self.model, self.data)
            track(self.viewer, self.model)
            scn = self.viewer.user_scn
            mujoco.mjv_initGeom(scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([0.05, 0, 0]), np.array([0.0, 0.0, -1.0]),
                                np.eye(3).flatten(), np.array([1.0, 0.25, 0.2, 0.85]))
            scn.ngeom = 1
            self.marker_geom = scn.geoms[0]
        self.reset()

    def reset(self):
        """Stand him in the home pose at the origin."""
        key = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "home")
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)
        mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()

    def alive(self):
        return self.viewer is None or self.viewer.is_running()

    def rest(self, seconds):
        """Keep the window alive WITHOUT integrating physics.

        Real-time stepping at 500 Hz costs ~50% of a core even when he is standing perfectly
        still (measured 2026-08-23: viewer alone 4.1%, viewer + paced idle 53.3%, headless
        unpaced idle 73.0%). A settled dog does not need integrating - nothing is changing - so
        an idle session syncs the view and sleeps instead, which is the 4% case. Bill's desktop
        was lagging and repainting stale windows because this loop never stopped computing.
        """
        if self.viewer is not None:
            if not self.viewer.is_running():
                return
            self.data.xfrc_applied[:] = 0.0        # same spectator rule as walk()
            self.viewer.sync()
        time.sleep(seconds)

    def settled(self, tol=0.02):
        """Is he actually still? Joint AND base velocities, so a slow topple still counts as moving."""
        return float(np.max(np.abs(self.data.qvel))) < tol

    def idle(self, seconds, kp=KP, kd=KD, p=None):
        """Hold the stance so the window stays live (and he stays standing) between commands.
        Deliberately NOT abortable: standing still is what a stop puts him into, so honouring
        the abort flag here would return instantly forever and spin the worker at 100% CPU."""
        return walk(seconds, (0.0, 0.0, 0.0), p=p, kp=kp, kd=kd, session=self, settle=0.0,
                    abort=_NO_ABORT)

    def close(self):
        if self.viewer is not None:
            try:
                self.viewer.close()
            except Exception:
                pass
            self.viewer = None


# ------------------------------------------------------------------------------- postures
# Joint targets per leg (hip, thigh, calf), order FL FR RL RR. These are POSES HELD BY THE PD,
# not gait: nothing here translates the body, so they are the "in place" half of the vocabulary.
# STAND is the model's own home keyframe. FOLD is the tuck the bridge stand-up uses. The rest
# were tuned against the physics and every one is MEASURED (height, roll/pitch, torque, and
# whether he is still there five seconds later) - see `postures.py --suite`.
POSE = {
    # flat, weight on all four - the reference stance
    "stand":   [0.0, 0.90, -1.80] * 4,
    # haunches down, front legs propped: rear thigh/calf folded hard, front nearly straight
    "sit":     [0.0, 0.55, -1.10,  0.0, 0.55, -1.10,      # FL FR  front props up
                0.0, 1.75, -2.70,  0.0, 1.75, -2.70],     # RL RR  rear tucked under
    # belly down, all four folded - the pose he boots in and the safest place to leave him
    "lie":     [0.0, 1.30, -2.70] * 4,
    # play bow: front folded low, rear standing tall
    "stretch": [0.0, 1.45, -2.55,  0.0, 1.45, -2.55,      # front down
                0.0, 0.70, -1.45,  0.0, 0.70, -1.45],     # rear up
    # low and wide, still on all four feet - the base for sneaking, for ducking under things,
    # and for a stable brace. Not a fold: he can walk out of this one.
    "crouch":  [0.0, 1.15, -2.20] * 4,
    # tall and square: every joint pushed toward full extension. The intimidation stance, and
    # the one that sees furthest when a camera is fitted.
    "tall":    [0.0, 0.62, -1.25] * 4,
}
POSE["down"] = POSE["lie"]                                 # a dog owner says "down", not "lie"


def hold_pose(seconds, target, session, kp=KP, kd=KD, ramp=1.2, abort=None, settle=True):
    """Ramp the joints from wherever they are to `target` and hold. Returns the same shape of
    measurements walk() does, so a posture can be judged by the same numbers as a walk."""
    model, data = session.model, session.data
    dt = model.opt.timestep
    q_from = np.array(data.qpos[7:19], dtype=float)
    q_to = np.array(target, dtype=float)
    stopper = abort if abort is not None else session.abort
    heights, rolls, pitches, torques = [], [], [], []
    n = max(1, int(seconds / dt))
    pace = session.viewer is not None
    wall0 = time.perf_counter()
    for i in range(n):
        if stopper is not None and stopper.is_set():
            break
        a = min(1.0, (i * dt) / ramp) if ramp > 0 else 1.0
        # cosine ease: a linear ramp into a folded pose drops him onto his hocks
        a = 0.5 - 0.5 * math.cos(math.pi * a)
        tgt = q_from + (q_to - q_from) * a
        q, dq = data.qpos[7:19], data.qvel[6:18]
        data.ctrl[:12] = kp * (tgt - q) - kd * dq
        mujoco.mj_step(model, data)
        if session.viewer is not None:
            if not session.viewer.is_running():
                break
            data.xfrc_applied[:] = 0.0            # same spectator rule as walk()
            session.viewer.sync()
        heights.append(float(data.qpos[2]))
        w, x, y, z = data.qpos[3:7]
        rolls.append(abs(np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))))
        pitches.append(abs(np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))))
        torques.append(float(np.max(np.abs(data.ctrl[:12]))))
        if pace:
            lag = (i + 1) * dt - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)
    tail = slice(len(heights) // 2, None) if heights else slice(0, 0)
    return {"height": float(np.mean(heights[tail])) if heights else 0.0,
            "roll": float(np.mean(rolls[tail])) if rolls else 0.0,
            "pitch": float(np.mean(pitches[tail])) if pitches else 0.0,
            "max_torque": float(np.max(torques)) if torques else 0.0,
            "settled_height": float(heights[-1]) if heights else 0.0,
            "fell": bool(rolls and max(rolls[tail]) > 45.0)}


def walk(seconds=6.0, cmd=(0.3, 0.0, 0.0), p=None, kp=KP, kd=KD, view=False,
         marker=None, settle=1.0, scene=None, session=None, abort=None):
    """Run the trot and MEASURE it. `cmd` is either a fixed (vx, vy, vyaw) tuple or a
    CONTROLLER: a callable cmd(t, pose) -> (vx, vy, vyaw) with pose = (x, y, yaw) in the world
    frame. A controller may set `.done = True`; the run then holds for `settle` seconds and
    stops early. `marker` = (x, y) draws a target sphere in the viewer. The trajectory is
    returned as `traj` = [(t, x, y, yaw), ...] at 100 Hz for scoring.

    `session` = a Session to run inside: his pose carries over from the last command and the
    window stays open. Without one the behaviour is unchanged - fresh world, reset to home,
    window opened and closed around this run - because that is what every scored suite needs."""
    p = {**DEFAULTS, **(p or {})}
    if session is not None:
        model, data = session.model, session.data
    else:
        model, data = load(scene)
    feet = foot_geom_ids(model)
    # a controller that needs the physics (a ray sensor) gets it before the first step
    if callable(cmd) and hasattr(cmd, "attach"):
        cmd.attach(model, data)
    # obstacle geoms are named obs_*; contacts with them are MEASURED from the physics
    obs_geoms = {g for g in range(model.ngeom)
                 if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("obs_")}
    obs_contacts = 0
    qadr = {leg: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                                     f"{leg}_hip_joint")] for leg in LEGS}
    # start from the model's home pose so the legs are already under him - but NOT in a session,
    # where the whole point is that he carries on from wherever the last command left him
    if session is None:
        mujoco.mj_resetDataKeyframe(model, data,
                                    mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home"))
        mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    n = int(seconds / dt)
    start_xy = data.qpos[:2].copy()

    def _yaw():
        w, x, y, z = data.qpos[3:7]
        return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    yaw0 = _yaw()
    yaw_prev = yaw0
    yaw_acc = 0.0                                   # unwrapped, so multi-turn runs are honest
    heights, rolls, pitches, torques, clearances = [], [], [], [], []
    peak_per_joint = np.zeros(12)      # per-actuator: knees allow 45.43, hips/thighs 23.7
    viewer = None
    marker_geom = None
    own_viewer = False
    if session is not None:
        viewer, marker_geom = session.viewer, session.marker_geom      # borrowed, not ours to close
        if marker_geom is not None:
            marker_geom.pos[:] = ((float(marker[0]), float(marker[1]), 0.05) if marker is not None
                                  else (0.0, 0.0, -1.0))               # park it underground if none
    elif view:
        # aliased: a bare `import mujoco.viewer` here would bind the name `mujoco` locally and
        # shadow the module for the whole function, which it did on the first run.
        import mujoco.viewer as _mjv
        viewer = _mjv.launch_passive(model, data)
        own_viewer = True
        track(viewer, model)                        # camera follows him
        if marker is not None:
            scn = viewer.user_scn
            mujoco.mjv_initGeom(scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([0.05, 0, 0]), np.array([marker[0], marker[1], 0.05]),
                                np.eye(3).flatten(), np.array([1.0, 0.25, 0.2, 0.85]))
            scn.ngeom = 1
            marker_geom = scn.geoms[0]

    traj = []
    done_at = None
    i = -1                       # a zero-step run must still report; see the guard after the loop
    controller = cmd if callable(cmd) else None
    gait = TrotGait(p)
    stopper = abort if abort is not None else (session.abort if session is not None else None)
    # A WATCHED run is paced to real time. Headless stays flat out - that is the point of a sim -
    # but a window stepping as fast as the CPU allows burns a core for a dog standing still,
    # starves the desktop compositor, and animates at ~10x speed.
    pace = session is not None and session.viewer is not None
    wall0 = time.perf_counter()
    for i in range(n):
        if stopper is not None and stopper.is_set():
            break                    # STOP: drop the command and let the stance hold him
        t = i * dt
        if controller is not None:
            pose = (float(data.qpos[0]), float(data.qpos[1]), _yaw())
            raw = controller(t, pose)
            if done_at is None and getattr(controller, "done", False):
                done_at = t
        else:
            raw = cmd
        # Early stop after parking is for SCORING. With a viewer open, hold instead - Bill missed
        # two spectator runs because the window vanished one second after the park.
        if done_at is not None and t - done_at >= settle and viewer is None:
            break
        hold = np.array([data.qpos[qadr[leg] + j] for leg in LEGS for j in range(3)])
        target_q = gait.step(t, raw, dt, hold_q=hold)
        c = gait.c
        for k, leg in enumerate(LEGS):
            ph = gait.last_phases[leg]
            if gait.cycling and ph >= p["duty"]:
                u_sw = (ph - p["duty"]) / (1.0 - p["duty"])
                if 0.3 < u_sw < 0.7:
                    clearances.append(float(data.geom_xpos[feet[leg]][2] - R_FOOT))
        q, dq = data.qpos[7:19], data.qvel[6:18]
        data.ctrl[:12] = kp * (target_q - q) - kd * dq
        # A SPECTATOR IS A SPECTATOR. MuJoCo's viewer lets the user shove the model (double-click
        # selects a body, Ctrl-drag applies a force) and a shove on a PD-held leg reads as hundreds
        # of Nm. A shove arrives as an external wrench in data.xfrc_applied, so zeroing THAT - our
        # own array, written on our own thread - neutralises it before it can enter the integrator.
        #
        # DO NOT "fix" this by writing to viewer.perturb instead. That was the 2026-08-21 attempt,
        # and it is what the notorious 367.6 Nm reading actually WAS: mutating the viewer's perturb
        # struct from the physics thread every step destabilised the sim until MuJoCo auto-reset it
        # to the model spawn pose (base 0.445 m, joints 0), whereupon the PD saw a 1.8 rad error.
        # MEASURED 2026-08-22 with nobody touching the mouse - perturb-writes ON: 367.6 Nm and a
        # mid-run reset at t=87.0 s; OFF: 24.7 Nm, identical to headless, three runs each. The cure
        # was the disease, and every watched run between those dates carried a corrupted torque.
        if viewer is not None:
            data.xfrc_applied[:] = 0.0
        mujoco.mj_step(model, data)
        if viewer is not None:
            if not viewer.is_running():           # Bill closed the window: stop, don't linger
                break
            tgt = getattr(controller, "target", None)   # a touring controller moves the marker
            if marker_geom is not None and tgt is not None:
                marker_geom.pos[:] = (float(tgt[0]), float(tgt[1]), 0.05)
            viewer.sync()

        yaw_now = _yaw()
        dyaw = yaw_now - yaw_prev
        if dyaw > np.pi:
            dyaw -= 2 * np.pi
        elif dyaw < -np.pi:
            dyaw += 2 * np.pi
        yaw_acc += dyaw
        yaw_prev = yaw_now

        if i % 10 == 0:
            traj.append((t, float(data.qpos[0]), float(data.qpos[1]), yaw_now))
        if obs_geoms:
            for ci in range(data.ncon):
                c = data.contact[ci]
                if c.geom1 in obs_geoms or c.geom2 in obs_geoms:
                    obs_contacts += 1
                    break
        heights.append(float(data.qpos[2]))
        w, x, y, z = data.qpos[3:7]
        rolls.append(abs(np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))))
        pitches.append(abs(np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))))
        torques.append(float(np.max(np.abs(data.ctrl[:12]))))
        np.maximum(peak_per_joint, np.abs(data.ctrl[:12]), out=peak_per_joint)
        if pace:
            lag = (i + 1) * dt - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)
    if viewer is not None and own_viewer:
        viewer.close()          # a session's window outlives the run; only close what we opened

    # A run can end before its first step: in a session the window may be closed while he is
    # standing, and the loop breaks at i=0. Every summary below then averages an empty list
    # (numpy warns and returns nan) and `traj[-1]` raises, which killed the session thread on
    # console exit. Fill in the current state so a zero-step run is a valid, boring result.
    if not heights:
        heights = [float(data.qpos[2])]
        rolls, pitches, torques = [0.0], [0.0], [0.0]
    if not traj:
        traj = [(0.0, float(data.qpos[0]), float(data.qpos[1]), _yaw())]

    moved = data.qpos[:2] - start_xy
    elapsed = (i + 1) * dt
    eff = max(elapsed - 0.5, 1e-6)                   # discount the ramp
    fixed = None if controller is not None else tuple(cmd)
    return {"cmd": fixed if fixed is not None else "controller",
            "moved_m": float(moved[0]), "lateral_m": float(moved[1]),
            "speed": float(moved[0] / eff), "target_speed": fixed[0] if fixed else 0.0,
            "lat_speed": float(moved[1] / eff),
            "yaw_rad": float(yaw_acc), "yaw_rate": float(yaw_acc / eff),
            "height": float(np.mean(heights[len(heights)//3:])),
            "roll": float(np.mean(rolls)), "pitch": float(np.mean(pitches)),
            "max_torque": float(np.max(torques)),
            "saturated": _saturation(model, peak_per_joint),
            "min_clear_mm": float(np.min(clearances) * 1000) if clearances else 0.0,
            "ik_fail": gait.ik_fail, "fell": bool(np.min(heights) < 0.12),
            "traj": traj, "elapsed": float(elapsed), "done_at": done_at,
            "obstacle_contact_steps": obs_contacts}


def report(v) -> None:
    track = (v["speed"] / v["target_speed"] * 100) if v["target_speed"] else 0.0
    print(f"    cmd vx={v['cmd'][0]:.2f} vy={v['cmd'][1]:.2f} vyaw={v['cmd'][2]:.2f}")
    print(f"      travelled      {v['moved_m']:+6.2f} m fwd, {v['lateral_m']:+.2f} m lateral")
    print(f"      speed          {v['speed']:6.2f} m/s vs {v['target_speed']:.2f} commanded"
          f"   ({track:.0f}% tracking)")
    print(f"      body height    {v['height']*100:6.1f} cm     roll/pitch "
          f"{v['roll']:.1f}/{v['pitch']:.1f} deg")
    print(f"      foot clearance {v['min_clear_mm']:6.1f} mm min during swing")
    print(f"      peak torque    {v['max_torque']:6.1f} Nm of 23.7"
          f"      IK failures {v['ik_fail']}")
    print(f"      {'FELL' if v['fell'] else 'stayed up'}")


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 twin - IK and trot")
    ap.add_argument("--ik-check", action="store_true")
    ap.add_argument("--walk", action="store_true")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--vx", type=float, default=0.3)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--vyaw", type=float, default=0.0)
    for k, d in DEFAULTS.items():
        ap.add_argument(f"--{k}", type=float, default=d)
    a = ap.parse_args()

    if a.ik_check or not (a.walk or a.view):
        rc = ik_check()
        if rc or not (a.walk or a.view):
            return rc
    p = {k: getattr(a, k) for k in DEFAULTS}
    print("\n  trot  period %.2fs  duty %.2f  lift %.3fm  height %.3fm"
          % (p["period"], p["duty"], p["lift"], p["height"]))
    print("  " + "-" * 60)
    v = walk(a.seconds, (a.vx, a.vy, a.vyaw), p, view=a.view)
    report(v)
    print("  " + "-" * 60 + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
