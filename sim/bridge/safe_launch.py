"""Bridge stage launcher - refuses to start unless the isolation is actually in place.

The bridge stage is the ONLY part of this project that can reach real hardware, because
unitree_mujoco speaks the SAME DDS topics as the real dog. That is the entire point of it, and
it is the entire hazard. Two config values are all that separate a virtual dog from a real one:

    INTERFACE  must be "lo"      - loopback only; a real NIC can carry LowCmd off this machine
    DOMAIN_ID  must not be 0     - 0 is the real robot's default domain

A comment in a README does not enforce that. This does. It reads the live config, checks the
network, and exits non-zero rather than launching into an unsafe state.

Note this is a legs-move hazard, not a brick hazard - DDS cannot touch the firmware. But a Go2
that starts walking because a sim leaked onto the LAN is its own bad day.

    python3 safe_launch.py            check and launch
    python3 safe_launch.py --check    check only, launch nothing
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

SIM_DIR = Path(os.getenv("O2_UNITREE_MUJOCO", Path.home() / "unitree_mujoco")) / "simulate_python"
CONFIG = SIM_DIR / "config.py"

# From the repo README: the dog's AP, its internal address, and it on the phone hotspot.
DOG_ADDRESSES = ("192.168.12.1", "192.168.123.161", "172.20.10.4")


def read_config():
    if not CONFIG.exists():
        return None, f"config not found at {CONFIG}"
    text = CONFIG.read_text(encoding="utf-8")
    out = {}
    for key in ("ROBOT", "DOMAIN_ID", "INTERFACE", "USE_JOYSTICK"):
        m = re.search(rf"^{key}\s*=\s*([^#\n]+)", text, re.M)
        out[key] = m.group(1).strip().strip('"').strip("'") if m else None
    return out, None


def ping(host: str) -> bool:
    exe = shutil.which("ping")
    if not exe:
        return False
    try:
        r = subprocess.run([exe, "-c", "1", "-W", "1", host],
                           capture_output=True, timeout=6)
        return r.returncode == 0
    except (subprocess.TimeoutExpired, OSError):
        return False


def check(verbose=True):
    """Returns (ok, findings). Every failure is a refusal, not a warning."""
    findings = []
    cfg, err = read_config()
    if err:
        return False, [("config", False, err)]

    iface = cfg.get("INTERFACE")
    findings.append(("INTERFACE is loopback", iface == "lo",
                     f'INTERFACE = {iface!r} (must be "lo")'))

    dom_raw = cfg.get("DOMAIN_ID")
    try:
        dom = int(dom_raw)
        dom_ok = dom != 0
    except (TypeError, ValueError):
        dom, dom_ok = None, False
    findings.append(("DOMAIN_ID is not the robot's", dom_ok,
                     f"DOMAIN_ID = {dom_raw} (0 is the real robot's default)"))

    findings.append(("ROBOT is go2", cfg.get("ROBOT") == "go2",
                     f"ROBOT = {cfg.get('ROBOT')!r}"))

    reachable = [a for a in DOG_ADDRESSES if ping(a)]
    findings.append(("the real dog is not on the network", not reachable,
                     f"responded: {', '.join(reachable)}" if reachable
                     else "no response from any known dog address"))

    env_dom = os.getenv("ROS_DOMAIN_ID") or os.getenv("CYCLONEDDS_DOMAIN")
    findings.append(("no conflicting domain in the environment",
                     env_dom in (None, "") or env_dom == str(dom),
                     f"env domain override = {env_dom!r}" if env_dom else "none set"))

    ok = all(f[1] for f in findings)
    if verbose:
        print()
        print("  bridge stage - isolation check")
        print("  " + "-" * 58)
        for name, passed, detail in findings:
            print(f"    {'ok  ' if passed else 'FAIL'}  {name}")
            print(f"          {detail}")
        print("  " + "-" * 58)
        print(f"    {'SAFE TO LAUNCH' if ok else 'REFUSING TO LAUNCH'}")
        print()
    return ok, findings


def main() -> int:
    ap = argparse.ArgumentParser(description="Launch the DDS bridge, but only if isolated")
    ap.add_argument("--check", action="store_true", help="check only; launch nothing")
    a = ap.parse_args()

    ok, _ = check()
    if not ok:
        print("  Fix the findings above. Nothing was started.\n")
        return 1
    if a.check:
        return 0

    py = Path.home() / "o2venv" / "bin" / "python"
    py = str(py) if py.exists() else sys.executable
    print(f"  launching {SIM_DIR / 'unitree_mujoco.py'}\n")
    return subprocess.call([py, "unitree_mujoco.py"], cwd=str(SIM_DIR))


if __name__ == "__main__":
    raise SystemExit(main())
