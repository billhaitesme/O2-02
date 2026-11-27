"""0/2-02 - the physics twin (Track B, the stand stage).

A virtual Go2 in MuJoCo. NO DDS, NO network, NO vendor SDK: this file cannot reach the real
dog, by construction. That is the bridge stage's job and it gets its own careful setup.

Model: MuJoCo Menagerie `unitree_go2` (vendored in models/, Apache-2.0 / BSD-3 - see its LICENSE).

    uv run --with "mujoco<3.12" --with numpy python o2_mujoco.py --view
    uv run --with "mujoco<3.12" --with numpy python o2_mujoco.py --check
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
SCENE = HERE / "models" / "unitree_go2" / "scene.xml"

# Actuator order, READ FROM go2.xml (not assumed): FL, FR, RL, RR x (hip, thigh, calf).
# The first version of this file said FR, FL, RR, RL - wrong. hold() survived it only because
# it indexes positionally; anything using named lookup would have produced exactly the
# "walks drunk" failure. Corrected 2026-08-21 by reading the model.
JOINTS = ("FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
          "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf")
LEGS = ("FL", "FR", "RL", "RR")

# Geometry, all derived from go2.xml - no invented numbers.
L_THIGH = 0.213      # FL_calf body offset within FL_thigh: (0, 0, -0.213)
L_CALF = 0.213       # foot geom pos within the calf body: (-0.002, 0, -0.213)
R_FOOT = 0.022       # foot sphere radius
Y_ABDUCT = 0.0955    # thigh body y-offset from the hip
HIP_XY = {"FL": (0.1934, 0.0465), "FR": (0.1934, -0.0465),
          "RL": (-0.1934, 0.0465), "RR": (-0.1934, -0.0465)}
# Joint limits from the model's default classes (radians).
LIM_ABDUCT = (-1.0472, 1.0472)
LIM_HIP_FRONT = (-1.5708, 3.4907)
LIM_HIP_BACK = (-0.5236, 4.5379)
LIM_KNEE = (-2.7227, -0.83776)       # knee only ever bends one way
NOMINAL_Z = 0.27                      # the home keyframe's base height

# Standing gains. Pure position hold - the walk stage replaces this with a real policy.
KP, KD = 60.0, 5.0


def track(viewer, model, distance=1.6, azimuth=135.0, elevation=-20.0):
    """Put the viewer camera in TRACKING mode on the dog's base (Bill, 2026-08-21: "make the
    camera in tracking mode"). The camera follows him wherever he walks; drag still orbits and
    the wheel still zooms, relative to him. The body is the one carrying the free joint - found
    by name with a fallback to the joint table, so it never depends on a guessed name."""
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    if body < 0:
        body = int(model.jnt_bodyid[0])          # joint 0 is the free joint
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = body
    viewer.cam.distance = distance
    viewer.cam.azimuth = azimuth
    viewer.cam.elevation = elevation


def load(scene=None):
    model = mujoco.MjModel.from_xml_path(str(scene or SCENE))
    data = mujoco.MjData(model)
    return model, data


def home_pose(model, data):
    """The MJCF's own `home` keyframe: standing, feet under him."""
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, key)
    mujoco.mj_forward(model, data)
    return data.qpos[7:19].copy()      # 12 joint targets (skip the free joint)


def hold(model, data, target):
    """PD torque hold. Stage B1 asks one question: does he stand up and stay standing?"""
    q = data.qpos[7:19]
    dq = data.qvel[6:18]
    data.ctrl[:12] = KP * (target - q) - KD * dq


def settle(model, data, seconds=3.0, target=None):
    """Step physics with the hold controller. Returns a verdict dict."""
    target = home_pose(model, data) if target is None else target
    n = int(seconds / model.opt.timestep)
    heights, pitches, rolls = [], [], []
    for _ in range(n):
        hold(model, data, target)
        mujoco.mj_step(model, data)
        heights.append(float(data.qpos[2]))
        w, x, y, z = data.qpos[3:7]
        rolls.append(np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))))
        pitches.append(np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))))
    tail = slice(-max(1, n // 5), None)         # judge on the last 20%
    return {
        "height_m": float(np.mean(heights[tail])),
        "height_drift_mm": float((heights[-1] - heights[len(heights) // 2]) * 1000),
        "roll_deg": float(np.mean(np.abs(rolls[tail]))),
        "pitch_deg": float(np.mean(np.abs(pitches[tail]))),
        "max_torque_Nm": float(np.max(np.abs(data.ctrl[:12]))),
        "seconds": seconds,
    }


def check(seconds=5.0) -> int:
    """stand acceptance: he stands, stays up, and stays level. No dog, no DDS, no window."""
    model, data = load()
    v = settle(model, data, seconds)
    ok = (0.24 < v["height_m"] < 0.36 and v["roll_deg"] < 5 and v["pitch_deg"] < 5
          and abs(v["height_drift_mm"]) < 20)
    print()
    print("  0/2-02 physics twin - the stand stage (stand and hold)")
    print("  ---------------------------------------------------")
    print(f"    body height      {v['height_m']*100:6.1f} cm   (keyframe 27; PD hold sags ~1.5, no gravity comp)")
    print(f"    drift            {v['height_drift_mm']:+6.1f} mm   (settling, want |x| < 20)")
    print(f"    roll / pitch     {v['roll_deg']:5.2f} / {v['pitch_deg']:.2f} deg   (want < 5)")
    print(f"    peak joint torque{v['max_torque_Nm']:6.1f} Nm   (motor limit 23.7)")
    print("  ---------------------------------------------------")
    print(f"    {'STANDS' if ok else 'DOES NOT STAND'}  after {seconds:.0f}s")
    print()
    return 0 if ok else 1


def view(seconds=None) -> int:
    """Interactive window - drag to orbit, scroll to zoom, real-time paced."""
    import mujoco.viewer
    model, data = load()
    target = home_pose(model, data)
    print("  0/2-02 twin: drag to orbit, scroll to zoom, close the window to quit.")
    with mujoco.viewer.launch_passive(model, data) as v:
        track(v, model)
        start = time.time()
        while v.is_running():
            if seconds and time.time() - start > seconds:
                break
            t0 = time.time()
            hold(model, data, target)
            mujoco.mj_step(model, data)
            v.sync()
            lag = model.opt.timestep - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 physics twin (no DDS, no dog)")
    ap.add_argument("--view", action="store_true", help="open the interactive window")
    ap.add_argument("--check", action="store_true", help="headless stand acceptance test")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()
    if a.view:
        return view(a.seconds if a.seconds != 5.0 else None)
    return check(a.seconds)


if __name__ == "__main__":
    raise SystemExit(main())
