"""Read the dog's LowState off DDS and prove the bridge works.

This is the whole point of the bridge stage in one file: unitree_mujoco publishes the SAME
topics the real robot publishes, so this subscriber is not a simulator client - it is a ROBOT
client that happens to be pointed at a simulator. The identical code, with a different domain
and interface, reads the real Ø2-02.

Which is also why it must never be run carelessly: see safe_launch.py. Loopback, non-zero
domain, dog not on the network.

    python3 listen.py                 # 5 seconds of LowState from the sim
    python3 listen.py --seconds 30
"""
from __future__ import annotations

import argparse
import os
import time

DOMAIN = int(os.getenv("O2_DDS_DOMAIN", "1"))
IFACE = os.getenv("O2_DDS_IFACE", "lo")

JOINT_NAMES = ("FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf",
               "RR_hip", "RR_thigh", "RR_calf", "RL_hip", "RL_thigh", "RL_calf")


def main() -> int:
    ap = argparse.ArgumentParser(description="Subscribe to the dog's LowState over DDS")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()

    if IFACE != "lo" or DOMAIN == 0:
        print(f"  REFUSING: iface={IFACE!r} domain={DOMAIN} - "
              f'the bridge only runs on "lo" with a non-zero domain.')
        return 2

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

    ChannelFactoryInitialize(DOMAIN, IFACE)
    seen = {"n": 0, "last": None}

    def on_state(msg: "LowState_") -> None:
        seen["n"] += 1
        seen["last"] = msg

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_state, 10)

    print(f"\n  listening on rt/lowstate  (domain {DOMAIN}, interface {IFACE})")
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        time.sleep(0.1)
    elapsed = time.time() - t0

    print("  " + "-" * 58)
    if not seen["n"]:
        print("    NO MESSAGES. Is unitree_mujoco running on the same domain?")
        print("  " + "-" * 58 + "\n")
        return 1

    m = seen["last"]
    print(f"    {seen['n']} messages in {elapsed:.1f}s  ({seen['n']/elapsed:.0f} Hz)")
    try:
        imu = m.imu_state
        print(f"    imu quat      {[round(float(q), 3) for q in imu.quaternion]}")
        print(f"    imu rpy       {[round(float(r), 3) for r in imu.rpy]}")
    except Exception as e:
        print(f"    imu unreadable: {e}")
    try:
        print("    joint q (rad):")
        for i in range(0, 12, 3):
            row = "  ".join(f"{JOINT_NAMES[i+k]:>9} {m.motor_state[i+k].q:+.3f}" for k in range(3))
            print(f"      {row}")
    except Exception as e:
        print(f"    motor_state unreadable: {e}")
    print("  " + "-" * 58)
    print("    BRIDGE LIVE - this is robot-shaped data, from a simulator.\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
