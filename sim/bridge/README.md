# The bridge stage — sim == real

`unitree_mujoco` running in WSL, publishing the **same DDS topics the real Ø2-02 publishes.** A client
written against this is not a simulator client — it is a robot client pointed at a simulator. Change the
domain ID and the interface and the identical code reads the real dog.

That is the entire point, and it is the entire hazard. Everything in this directory exists to make the
first true and the second impossible.

## The isolation, enforced not described

| value | must be | why |
|---|---|---|
| `INTERFACE` | `"lo"` | loopback only — a real NIC can carry `LowCmd` off this machine |
| `DOMAIN_ID` | not `0` | 0 is the real robot's default domain |
| the dog | unreachable | pinged on all three known addresses before every launch |

`safe_launch.py` reads the live config, checks the network, and **exits 1 rather than launch** into
any unsafe state. Verified fail-closed 2026-08-21 on both paths that matter: missing config → exit 1;
`DOMAIN_ID=0` + `INTERFACE=eth0` → both checks FAIL, refuses, exit 1.

Note the box itself sits on `172.20.10.6` — one digit from where the dog lives when tethered
(`172.20.10.4`). The isolation is not theoretical.

It is a **legs-move** hazard, not a brick hazard: DDS cannot touch the firmware.

## Files

| file | what |
|---|---|
| `setup_wsl.sh` | one-shot, **no sudo**: builds cyclonedds, makes the venv, installs the SDK, forces the isolation values into `config.py` |
| `safe_launch.py` | the guard; `--check` to inspect, no flag to check-then-launch |
| `listen.py` | subscribes to `rt/lowstate` and prints joint angles + IMU — the proof of life |

## Run it

From PowerShell (Git Bash rewrites `/mnt/c/...` paths — don't use it for these):

```
wsl.exe -d Ubuntu-24.04 -- /home/billdozer/o2venv/bin/python "/mnt/c/.../sim/bridge/safe_launch.py"
wsl.exe -d Ubuntu-24.04 -- /home/billdozer/o2venv/bin/python "/mnt/c/.../sim/bridge/listen.py"
```

Or double-click **`scripts\O2 Bridge.bat`** in the repo root.

## Two boundary rules, learned the hard way

1. **Scripts as files, never inline.** `wsl.exe -- bash -lc '...'` silently loses variable assignments
   across the Windows→WSL boundary: `A=hello; echo $A` prints empty. That turned
   `CMAKE_INSTALL_PREFIX=$HOME/...` into an unwritable root path and the build exited 0 having
   installed nothing. The same mangling made a toolchain probe report "cmake OK" for a cmake that was
   not installed.
2. **No sudo.** `sudo` needs a password here and that is not the assistant's to handle. gcc/g++/make
   were already present; cmake comes from pip into the venv. If a compiler is ever missing, the script
   says so and stops — that is an apt job for Bill.

## What this is for

Not walking — the scripted trot in `../o2_gait.py` does that natively on Windows with no DDS. The
bridge is for developing the **client side**: the on-dog agent's sport-mode calls, the IX-D command
plumbing, telemetry readers. Prove them against this, then point them at the real dog with a two-line
config change.

## The body client — rung 6, SOLVED (`go2body.py`, 2026-08-22)

Track A's Body contract over the real robot's wire protocol. **The plumbing works, and locomotion
over the wire now works too.** The dog walks forward, straight, over DDS. The "walks backward"
symptom was a bug in *stock unitree_mujoco*, not in this client — see "The bug, found and fixed".

### What works, verified
- **Link**: `DdsLink` opens only through the same isolation checks as `safe_launch.py` (loopback,
  non-zero domain, dog unreachable), publishes `rt/lowcmd`, subscribes `rt/lowstate` and
  `rt/sportmodestate`.
- **Wire mapping**: the twin's joint order is FL,FR,RL,RR; the wire's is FR,FL,RR,RL. Remapped in one
  place and **verified physically** — lifting twin-FL tips the body left-side-down and nose-down, the
  front-left corner. The bridge is internally consistent too (its sensor order matches its actuator
  order, checked name by name).
- **Stand up**: damp → tuck → extend → settle, the sequence the real Go2 uses. A naive ramp from an
  arbitrary leg pose rolled the virtual dog onto his back (roll +51° → −179°).
- **Safe exit**: every exit path sends damping frames. The bridge holds the last torques forever when
  commands stop — the real dog damps itself, the simulator does not.
- **Loop**: 250 Hz measured exactly, gait fed the measured `dt`, sim confirmed at 200 Hz real time
  (1.00 s of sim per second of wall, idle *and* under command load).

### The finding that does transfer: gains are not portable
Measured in-process against the bridge's own model, 8 s at cmd 0.408 (forward metres / peak torque):

| gains | moved | peak τ |
|---|---|---|
| kp 200 kd 9 — **the twin's** | **−0.562 m** | 113 Nm |
| kp 120 kd 7 | +0.744 | 73 |
| **kp 80 kd 6 — chosen** | **+0.850** | 51 |
| kp 60 kd 5 | +0.337 | 25 |

A 2×2 of {model} × {timestep} showed both contribute and compound: the twin steps at 500 Hz and
unitree_mujoco at 200 Hz, and the two models' foot contacts differ (the bridge dog rides ~3 cm taller
under the same gait). At matched rate *and* gains the bridge model still covers half the twin's
distance. **The gait law transfers between simulators; the numbers do not** — the same reason the real
dog will use sport mode rather than this gait.

### The bug, found and fixed (2026-08-22)
The gait walked **forward** in-process against the bridge's own model, but **backward ~0.6 m/s** over
DDS — straight, upright, everything else equal. The cause is in **stock `unitree_mujoco`**, not this
client.

**Root cause, proven by controlled intervention.** `UnitreeSdk2Bridge.LowCmdHandler` computes each
joint's PD torque from `mj_data.sensordata`. MuJoCo fills `sensordata` from the *pre-integration*
state during `mj_step`, so it lags the live `qpos/qvel` by ~one physics step (5 ms at 200 Hz). That
stale **velocity** in the `kd·dq` damping term, driven through a fast trot, inverts the net foot
force → backward, plus a chaotic lateral drift (±2–3 m, flipping sign run to run — the signature of
an unstable regime, not a bias). Change one thing — recompute the PD every step from **live
`qpos/qvel`** — and it flips to clean forward. Nothing else changed:

| bridge PD reads | walk (cmd 0.408, kp80/kd6, 6 s) |
|---|---|
| stock `sensordata` (pre-integration) | **−4.2 m backward**, ±2–3 m lateral |
| **live `qpos/qvel`** (the fix) | **+0.65 m forward**, < 1 cm lateral, 3/3 reproducible |

**How it was localised** (each ruled *in or out* by measurement, not argument): the reference is a
correct symmetric trot, delivered at ~250/s with ≤5 ms gaps and tracked to the joint (so: not the
command, not the mapping, not stutter); an in-process **loopback** — same async client, same 200 Hz
live-PD sim, no DDS — walks forward and *tolerates injected latency to 50 ms* (so: not latency, not
the async structure); the only surviving difference was that the loopback reads live `qpos` while the
stock bridge reads `sensordata`. Fixing exactly that fixed the walk.

**The fix:** `patches/fix_pd_live_state.py` (applied by `setup_wsl.sh`, step 6). Adds
`ApplyControl()`, called every physics step, computing PD from live `qpos/qvel`; kept behind
`config.LIVE_PD` (default on) so the stock frozen-sensordata path still reproduces the bug for
regression.

**What it means for the real robot.** The client is correct — it sends a proper forward trot, and the
backward walk was a *simulator* artifact that the dog physically cannot reproduce: real Unitree motors
run their own high-rate PD against the **live encoder**, i.e. the "live state" that fixes the sim. So
locomotion is expected to be forward on hardware. (Speed still needs re-calibrating per model/rate —
0.12 m/s here vs the twin's 0.29 — a tuning matter, done empirically on the dog, not a direction or
safety issue. The real dog will most likely use sport mode for travel anyway; this proves the
low-level path is sound.)
