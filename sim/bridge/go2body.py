"""0/2-02 - the BODY over the real robot's wire protocol (rung 6).

Track A's Body contract, implemented on DDS. Today it talks to the virtual dog in unitree_mujoco
(WSL, loopback, domain 1); the same class points at the real dog by changing the domain and the
interface - and on the real dog the command path swaps from our low-level gait to sport mode.

What the bridge gives us, read from its source (unitree_sdk2py_bridge.py), not assumed:
  rt/lowcmd        LowCmd_   motor_cmd[i]: the bridge applies tau + kp*(q - q_meas) + kd*(dq - dq_meas)
  rt/lowstate      LowState_ motor_state[i].q/dq, imu_state.quaternion (w,x,y,z) / gyroscope
  rt/sportmodestate SportModeState_ position[3], velocity[3]  (the sim's ground-truth base pose)
  WIRE ORDER is the real robot's: FR, FL, RR, RL x (hip, thigh, calf). The twin's internal order
  is FL, FR, RL, RR. Remapped here, in one place.

SAFETY DOCTRINE (repo README):
  * This file never flashes anything and never reaches the real dog without the isolation guard:
    DdsLink refuses to open unless INTERFACE is loopback, DOMAIN is not 0, and none of the dog's
    known addresses answer a ping (the same checks as safe_launch.py).
  * Low-level joint control is for the SIMULATOR. On the real dog the legs are driven by sport
    mode; low-level is what burns knees. Go2LowLevelBody is therefore the bridge's body, and the
    sport-mode body (same contract, SportClient.Move) is a separate class built when the dog is on.
  * Watchdog: if the controller stops feeding commands, the loop sends zero-gain (damping only)
    frames and exits. A silent mind parks the body.

    # from WSL, with the simulator running (launched via safe_launch.py):
    ~/o2venv/bin/python go2body.py --stand            # limp -> home pose, hold, print pose
    ~/o2venv/bin/python go2body.py --walk 0.408 --seconds 10
    ~/o2venv/bin/python go2body.py --park 1.5 0.5     # approach-and-park over DDS
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
sys.path.insert(0, str(SIM))

import o2_gait as G            # noqa: E402  (the twin's gait law and calibration)
from o2_nav import ParkController, calibrate_soft   # noqa: E402

DOMAIN = int(os.getenv("O2_DDS_DOMAIN", "1"))
IFACE = os.getenv("O2_DDS_IFACE", "lo")
DOG_ADDRESSES = ("192.168.12.1", "192.168.123.161", "172.20.10.4")

# twin order -> wire order index. twin: FL(0-2) FR(3-5) RL(6-8) RR(9-11); wire: FR FL RR RL.
TWIN_LEGS = ("FL", "FR", "RL", "RR")
WIRE_LEGS = ("FR", "FL", "RR", "RL")
TWIN_TO_WIRE = [WIRE_LEGS.index(leg) * 3 + j for leg in TWIN_LEGS for j in range(3)]
WIRE_TO_TWIN = [TWIN_LEGS.index(leg) * 3 + j for leg in WIRE_LEGS for j in range(3)]
HOME_Q_TWIN = np.array([0.0, 0.9, -1.8] * 4)       # the model's home keyframe, per leg
# Loop rate. 500 Hz (the twin's timestep) measured 1.33x SLOW in Python over DDS (4.0 s of wall
# for 3.0 s of loop), which stretches the gait and breaks the calibration. 250 Hz has headroom;
# the gait is fed the MEASURED dt each tick, so timing error cannot silently change the stride.
LOOP_DT = 0.004
FOLD_Q_TWIN = np.array([0.0, 1.3, -2.7] * 4)       # legs tucked: the pose the sim starts lying in
IMU_SITE = (-0.0256, 0.0, 0.0423)                  # frame_pos rides the IMU site, not the base origin

# THE TWIN'S GAINS DO NOT TRANSFER. Measured 2026-08-22, in-process against the bridge's own model
# so DDS was not a variable, 8 s at cmd 0.408, forward metres / peak commanded torque:
#     kp 200 kd 9 (the twin's)  -0.562 m  113 Nm   <- WALKS BACKWARD
#     kp 120 kd 7               +0.744 m   73 Nm
#     kp  80 kd  6              +0.850 m   51 Nm   <- chosen
#     kp  60 kd  5              +0.337 m   25 Nm
# Why: the twin steps physics at 500 Hz, unitree_mujoco at 200 Hz (SIMULATE_DT 0.005), and the two
# models' foot contacts differ (the bridge dog rides 3 cm taller under the same gait). A 2x2 of
# {model} x {timestep} showed BOTH contribute and they compound; kp 200 is past the stability edge
# at 5 ms and the net motion reverses. Even at matched rate and gains the bridge model covers half
# the twin's distance, so this is a SECOND calibration, not a correction to the first.
# The gait LAW transfers between simulators; the NUMBERS do not - which is the same reason the real
# dog will use sport mode rather than this gait.
BRIDGE_KP, BRIDGE_KD = 80.0, 6.0


def _ping(host: str) -> bool:
    import shutil
    import subprocess
    exe = shutil.which("ping")
    if not exe:
        return False
    try:
        return subprocess.run([exe, "-c", "1", "-W", "1", host], capture_output=True, timeout=6).returncode == 0
    except (subprocess.TimeoutExpired, OSError):
        return False


class DdsLink:
    """The wire. Refuses to open unless isolated."""

    def __init__(self, domain=DOMAIN, iface=IFACE):
        if iface != "lo":
            raise RuntimeError(f'REFUSING: interface {iface!r} is not loopback')
        if domain == 0:
            raise RuntimeError("REFUSING: domain 0 is the real robot's")
        up = [a for a in DOG_ADDRESSES if _ping(a)]
        if up:
            raise RuntimeError(f"REFUSING: the real dog answers on {up}")
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_, SportModeState_
        from unitree_sdk2py.utils.crc import CRC
        ChannelFactoryInitialize(domain, iface)
        self.low = None
        self.high = None
        self.n_low = 0
        self._sub_low = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub_low.Init(self._on_low, 10)
        self._sub_high = ChannelSubscriber("rt/sportmodestate", SportModeState_)
        self._sub_high.Init(self._on_high, 10)
        self._pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        self._pub.Init()
        self._cmd = unitree_go_msg_dds__LowCmd_()
        self._cmd.head[0], self._cmd.head[1] = 0xFE, 0xEF
        self._cmd.level_flag = 0xFF                 # low-level
        for i in range(20):
            self._cmd.motor_cmd[i].mode = 0x01      # servo mode
            self._cmd.motor_cmd[i].q = 0.0
            self._cmd.motor_cmd[i].dq = 0.0
            self._cmd.motor_cmd[i].tau = 0.0
            self._cmd.motor_cmd[i].kp = 0.0
            self._cmd.motor_cmd[i].kd = 0.0
        self._crc = CRC()

    def _on_low(self, msg):
        self.low = msg
        self.n_low += 1

    def _on_high(self, msg):
        self.high = msg

    def wait(self, seconds=5.0):
        t0 = time.time()
        while (self.low is None or self.high is None) and time.time() - t0 < seconds:
            time.sleep(0.02)
        if self.low is None:
            raise RuntimeError("no rt/lowstate - is unitree_mujoco running on this domain?")
        return True

    # -- state, in the twin's conventions ------------------------------------------------
    def q_twin(self):
        return np.array([self.low.motor_state[WIRE_LEGS.index(leg) * 3 + j].q for leg in TWIN_LEGS for j in range(3)])

    def dq_twin(self):
        return np.array([self.low.motor_state[WIRE_LEGS.index(leg) * 3 + j].dq for leg in TWIN_LEGS for j in range(3)])

    def yaw(self):
        w, x, y, z = self.low.imu_state.quaternion
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def pose(self):
        """(x, y, yaw) of the BASE ORIGIN in the world frame.

        rt/sportmodestate carries the position of the model's `frame_pos` sensor, which is mounted
        on the IMU SITE, not the base origin: site_pos = (-0.0256, 0, +0.0423) in the base frame
        (read from the model 2026-08-22). Unsubtracted, that made the dog appear to stand 4.2 cm
        taller over DDS than in-process (0.3136 vs 0.2713) - the two agree exactly once the offset
        is removed. The x/y lever also swings with yaw, which is small (2.6 cm) but real."""
        if self.high is None:
            return (0.0, 0.0, self.yaw())
        yaw = self.yaw()
        c, s = math.cos(yaw), math.sin(yaw)
        x = float(self.high.position[0]) - (c * IMU_SITE[0] - s * IMU_SITE[1])
        y = float(self.high.position[1]) - (s * IMU_SITE[0] + c * IMU_SITE[1])
        return (x, y, yaw)

    def base_height(self):
        """Base-origin height, with the IMU-site offset removed (see pose)."""
        return float(self.high.position[2]) - IMU_SITE[2] if self.high is not None else 0.0

    # -- commands ------------------------------------------------------------------------
    def send_targets(self, q_twin, kp, kd):
        """Joint position targets (twin order) with PD gains; the bridge applies the torque."""
        for i in range(12):
            m = self._cmd.motor_cmd[TWIN_TO_WIRE[i]]
            m.q = float(q_twin[i])
            m.dq = 0.0
            m.tau = 0.0
            m.kp = float(kp)
            m.kd = float(kd)
        self._cmd.crc = self._crc.Crc(self._cmd)
        self._pub.Write(self._cmd)

    def send_damp(self, kd=2.0):
        """Damping only - what a watchdog sends when the controller goes silent."""
        for i in range(12):
            m = self._cmd.motor_cmd[i]
            m.kp = 0.0
            m.kd = float(kd)
            m.tau = 0.0
        self._cmd.crc = self._crc.Crc(self._cmd)
        self._pub.Write(self._cmd)


class Go2LowLevelBody:
    """Runs the twin's TrotGait over the wire. Same law, same calibration, same (vx, vy, vyaw)."""

    def __init__(self, link: DdsLink, kp=BRIDGE_KP, kd=BRIDGE_KD):
        self.link = link
        self.kp, self.kd = kp, kd
        self.gait = G.TrotGait()
        self.t = 0.0

    def _ramp(self, q_from, q_to, seconds, kp_from, kp_to):
        n = max(1, int(seconds / LOOP_DT))
        for i in range(n):
            a = (i + 1) / n
            self.link.send_targets(q_from + (q_to - q_from) * a, kp_from + (kp_to - kp_from) * a,
                                   self.kd * a if kp_from == 0 else self.kd)
            time.sleep(LOOP_DT)

    def stand_up(self):
        """Damp -> fold the legs under the body -> extend to the home pose -> hold. A blind ramp from
        an arbitrary leg configuration rolled the virtual dog onto his back (measured 2026-08-22:
        roll +51 -> -179 degrees); the real Go2 stands up in exactly this sequence."""
        q0 = self.link.q_twin()
        for _ in range(int(0.5 / LOOP_DT)):         # damping: let the legs settle where they are
            self.link.send_damp()
            time.sleep(LOOP_DT)
        q0 = self.link.q_twin()
        self._ramp(q0, FOLD_Q_TWIN, 1.0, 0.0, self.kp)       # tuck, gains ramping in
        self._ramp(FOLD_Q_TWIN, HOME_Q_TWIN, 2.0, self.kp, self.kp)   # push up
        for _ in range(int(1.0 / LOOP_DT)):         # settle
            self.link.send_targets(HOME_Q_TWIN, self.kp, self.kd)
            time.sleep(LOOP_DT)

    def hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.link.send_targets(HOME_Q_TWIN, self.kp, self.kd)
            time.sleep(LOOP_DT)

    def run(self, command_fn, seconds, on_tick=None):
        """command_fn(t, pose) -> (vx, vy, vyaw) in COMMAND units (already calibrated)."""
        self.gait = G.TrotGait()
        t0 = time.time()
        next_t = t0
        t_prev = t0
        self.t = 0.0
        q = HOME_Q_TWIN
        self.overruns = 0
        while self.t < seconds:
            now = time.time()
            dt = max(1e-4, min(now - t_prev, 4 * LOOP_DT))   # measured, bounded
            t_prev = now
            pose = self.link.pose()
            raw = command_fn(self.t, pose)
            q = self.gait.step(self.t, raw, dt, hold_q=self.link.q_twin())
            self.link.send_targets(q, self.kp, self.kd)
            if on_tick is not None:
                on_tick(self.t, pose, raw)
            self.t += dt
            next_t += LOOP_DT
            lag = next_t - time.time()
            if lag > 0:
                time.sleep(lag)
            else:
                self.overruns += 1
        for _ in range(int(0.5 / LOOP_DT)):         # finish: hold the last targets briefly
            self.link.send_targets(q, self.kp, self.kd)
            time.sleep(LOOP_DT)


def main() -> int:
    ap = argparse.ArgumentParser(description="0/2-02 body over DDS (bridge)")
    ap.add_argument("--stand", action="store_true")
    ap.add_argument("--walk", type=float, metavar="CMD_VX", help="fixed forward command (twin units, e.g. 0.408)")
    ap.add_argument("--park", type=float, nargs=2, metavar=("X", "Y"), help="approach-and-park over DDS (world frame)")
    ap.add_argument("--seconds", type=float, default=10.0)
    a = ap.parse_args()

    link = DdsLink()
    link.wait()
    try:
        return _main(a, link)
    finally:
        # THE BRIDGE KEEPS THE LAST TORQUES FOREVER when commands stop (the real dog drops to
        # damping by itself; the simulator does not). Frozen torques from the first stand-up
        # flipped the virtual dog onto his side (measured 2026-08-22). Every exit damps.
        for _ in range(50):
            link.send_damp()
            time.sleep(LOOP_DT)


def _main(a, link) -> int:
    print(f"  link up: domain {DOMAIN} iface {IFACE}; lowstate {link.n_low} msgs; pose {tuple(round(v, 3) for v in link.pose())}")
    body = Go2LowLevelBody(link)

    print("  standing up ...")
    body.stand_up()
    x0, y0, yaw0 = link.pose()
    print(f"  standing: pose ({x0:+.3f}, {y0:+.3f}, {math.degrees(yaw0):+.1f} deg); q[FL] {np.round(link.q_twin()[:3], 3)}")
    if a.stand:
        print(f"  holding for {a.seconds:.0f} s ...")
        body.hold(a.seconds)
        return 0

    log = []
    if a.walk is not None:
        cmd = (a.walk, 0.0, 0.0)
        body.run(lambda t, pose: cmd, a.seconds, on_tick=lambda t, pose, raw: log.append((t, pose)))
        x1, y1, yaw1 = link.pose()
        eff = max(a.seconds - 0.5, 1e-6)
        print(f"  walked {x1 - x0:+.3f} m fwd, {y1 - y0:+.3f} m lat in {a.seconds:.1f} s -> {(x1 - x0) / eff:.3f} m/s "
              f"(twin at this cmd: 0.294); loop overruns {body.overruns}")
        return 0

    if a.park is not None:
        tx, ty = a.park
        ctl = ParkController((x0 + tx, y0 + ty))
        body.run(ctl, a.seconds, on_tick=lambda t, pose, raw: log.append((t, pose)))
        x1, y1, _ = link.pose()
        err = math.hypot(x0 + tx - x1, y0 + ty - y1)
        print(f"  park: {'PARKED' if ctl.done else 'not parked'} at t={ctl.parked_at}; final error {err * 100:.1f} cm")
        return 0 if ctl.done else 1
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as e:  # a silent or broken mind must never leave the body powered
        print(f"  ABORT: {e}")
        raise
