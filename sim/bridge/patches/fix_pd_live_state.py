"""Fix stock unitree_mujoco's motor PD so simulated locomotion matches the real robot.

THE BUG (found 2026-08-22, proven by controlled intervention):
Stock `UnitreeSdk2Bridge.LowCmdHandler` computes each joint's PD torque from `mj_data.sensordata`,
which MuJoCo fills from the *pre-integration* state during `mj_step` -- so it lags the live
`qpos/qvel` by ~one physics step (5 ms at 200 Hz). That stale VELOCITY in the `kd*dq` damping term,
driven through a fast trot, inverts the net foot force: the dog walks BACKWARD (~-4 m in 6 s) and
skitters sideways. It is a simulator artifact, NOT a client bug and NOT anything the real robot does
(real Unitree motors run their own high-rate PD against the LIVE encoder).

THE FIX:
Recompute the PD every physics step from LIVE `qpos/qvel` (what the loopback and the real motor do).
Measured result at cmd 0.408, kp80/kd6, over the DDS bridge:  stock -4.2 m backward  ->  fixed
+0.65 m forward, straight (lateral < 1 cm), reproducible across runs.

Kept behind config.LIVE_PD (default True) so the stock frozen-sensordata path stays reproducible
for regression. Idempotent; asserts every anchor so it can never silently no-op.

Applied by setup_wsl.sh; safe to run standalone:
    /home/billdozer/o2venv/bin/python .../patches/fix_pd_live_state.py
"""
from pathlib import Path
import py_compile

SIM = Path.home() / "unitree_mujoco" / "simulate_python"
BRIDGE = SIM / "unitree_sdk2py_bridge.py"
MAIN = SIM / "unitree_mujoco.py"
CONFIG = SIM / "config.py"


def once(text, old, new, tag):
    assert text.count(old) == 1, f"{tag}: expected 1 anchor, found {text.count(old)}"
    return text.replace(old, new)


# ---- config.py: the toggle -------------------------------------------------------------------
cfg = CONFIG.read_text(encoding="utf-8")
if "LIVE_PD" not in cfg:
    cfg = cfg.rstrip() + (
        "\n\nLIVE_PD = True  # recompute joint PD every physics step from LIVE qpos/qvel (the real\n"
        "                # motor's behaviour). False = stock frozen sensordata PD (walks backward).\n")
    CONFIG.write_text(cfg, encoding="utf-8")
    print("  config.py: LIVE_PD added")
else:
    print("  config.py: LIVE_PD already present")

# ---- bridge: live-state PD -------------------------------------------------------------------
b = BRIDGE.read_text(encoding="utf-8")
if "def ApplyControl" not in b:
    if "\nimport config\n" not in b:
        b = once(b, "import struct\n", "import struct\nimport config\n", "bridge import config")
    # counters + actuator->qpos/qvel address map, right after num_motor is known
    b = once(
        b,
        "        self.num_motor = self.mj_model.nu\n",
        "        self.num_motor = self.mj_model.nu\n"
        "        self.last_cmd = None                        # last LowCmd (for live-PD recompute)\n"
        "        self._qadr, self._dadr = [], []             # actuator i -> live qpos/qvel address\n"
        "        for _i in range(self.num_motor):\n"
        "            _j = int(self.mj_model.actuator_trnid[_i, 0])\n"
        "            self._qadr.append(int(self.mj_model.jnt_qposadr[_j]))\n"
        "            self._dadr.append(int(self.mj_model.jnt_dofadr[_j]))\n",
        "bridge __init__")
    # replace the stock frozen-sensordata handler
    stock = (
        "    def LowCmdHandler(self, msg: LowCmd_):\n"
        "        if self.mj_data != None:\n"
        "            for i in range(self.num_motor):\n"
        "                self.mj_data.ctrl[i] = (\n"
        "                    msg.motor_cmd[i].tau\n"
        "                    + msg.motor_cmd[i].kp\n"
        "                    * (msg.motor_cmd[i].q - self.mj_data.sensordata[i])\n"
        "                    + msg.motor_cmd[i].kd\n"
        "                    * (\n"
        "                        msg.motor_cmd[i].dq\n"
        "                        - self.mj_data.sensordata[i + self.num_motor]\n"
        "                    )\n"
        "                )\n")
    fixed = (
        "    def LowCmdHandler(self, msg: LowCmd_):\n"
        "        # Store the command. With config.LIVE_PD the sim loop recomputes PD every step from\n"
        "        # LIVE state (ApplyControl). Without it, fall back to the stock frozen-sensordata\n"
        "        # apply on message arrival (kept only so the original backward-walk bug reproduces).\n"
        "        self.last_cmd = msg\n"
        "        if not getattr(config, \"LIVE_PD\", True):\n"
        "            self._apply_frozen(msg)\n"
        "\n"
        "    def _apply_frozen(self, msg):\n"
        "        if self.mj_data != None:\n"
        "            for i in range(self.num_motor):\n"
        "                self.mj_data.ctrl[i] = (\n"
        "                    msg.motor_cmd[i].tau\n"
        "                    + msg.motor_cmd[i].kp * (msg.motor_cmd[i].q - self.mj_data.sensordata[i])\n"
        "                    + msg.motor_cmd[i].kd * (msg.motor_cmd[i].dq - self.mj_data.sensordata[i + self.num_motor])\n"
        "                )\n"
        "\n"
        "    def ApplyControl(self):\n"
        "        # LIVE-state PD, once per physics step (called from the sim loop when config.LIVE_PD).\n"
        "        # Reads post-integration qpos/qvel, NOT the one-step-stale sensordata. This is the fix.\n"
        "        msg = self.last_cmd\n"
        "        if msg is None or self.mj_data is None:\n"
        "            return\n"
        "        for i in range(self.num_motor):\n"
        "            mc = msg.motor_cmd[i]\n"
        "            q = self.mj_data.qpos[self._qadr[i]]\n"
        "            dq = self.mj_data.qvel[self._dadr[i]]\n"
        "            self.mj_data.ctrl[i] = mc.tau + mc.kp * (mc.q - q) + mc.kd * (mc.dq - dq)\n")
    b = once(b, stock, fixed, "bridge LowCmdHandler")
    BRIDGE.write_text(b, encoding="utf-8")
    print("  unitree_sdk2py_bridge.py: live-state ApplyControl added")
else:
    print("  unitree_sdk2py_bridge.py: already patched")

# ---- sim loop: drive ApplyControl each step --------------------------------------------------
m = MAIN.read_text(encoding="utf-8")
if "unitree.ApplyControl()" not in m:
    m = once(
        m,
        "        mujoco.mj_step(mj_model, mj_data)\n",
        "        if getattr(config, \"LIVE_PD\", True):\n"
        "            unitree.ApplyControl()          # live-state PD (see patches/fix_pd_live_state.py)\n"
        "        mujoco.mj_step(mj_model, mj_data)\n",
        "unitree_mujoco.py step")
    MAIN.write_text(m, encoding="utf-8")
    print("  unitree_mujoco.py: ApplyControl wired into the sim loop")
else:
    print("  unitree_mujoco.py: already patched")

for p in (BRIDGE, MAIN, CONFIG):
    py_compile.compile(str(p), doraise=True)
print("  all files compile; PD live-state fix in place")
