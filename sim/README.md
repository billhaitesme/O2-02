# `sim` — the Ø2-02 physics twin (Track B)

A virtual Go2 you can break for free.

**Why this exists is different from why Gary's sim exists.** Gary's sim is servo-preservation
work — his gaits are physically abusing his knees, and CMA-ES over the gait parameters is how that
gets fixed. **Ø2-02's body is fine.** He walks better out of the box than anything we would train.
This twin is not here to teach him to walk; it is here to be a *world* — somewhere navigation,
follow-me, patrol, approach-and-park, and the approval-gated locomotion ladder can be developed and
certified before the real dog ever runs them.

## Stages

| Stage | What | Where | Touches the dog? |
|---|---|---|---|
| **stand — stand and hold** | MuJoCo + the Go2 model + the spectator window | **Windows, native** | **no — no DDS exists in it** |
| walk — walking | a pretrained locomotion policy driving the twin | Windows | no |
| bridge — the bridge | `unitree_mujoco`: same DDS topics as the real robot, so code runs on sim or dog unchanged | WSL Ubuntu-24.04 | **the footgun lives here** |

The stand stage shipped 2026-08-21. stand and walk deliberately run **native on Windows with no DDS at all**, so
there is no path from them to the real robot. Only the bridge stage needs WSL, and only it can talk to hardware.

## Run it

Double-click **`scripts\O2 Spectator.bat`**, or:

```
uv run --with "mujoco<3.12" --with numpy python o2_mujoco.py --view
uv run --with "mujoco<3.12" --with numpy python o2_mujoco.py --check
```

`--view` opens the live window (drag to orbit, scroll to zoom). `--check` is the headless
acceptance test.

## stand result (2026-08-21, first run)

```
body height        25.5 cm   (keyframe 27; PD hold sags ~1.5, no gravity comp)
drift              -0.6 mm
roll / pitch      0.00 / 0.61 deg
peak joint torque   7.1 Nm   (motor limit 23.7)
STANDS after 5s
```

He stands, settles in under a second, and holds level at a third of the motors' torque budget.
The 1.5 cm sag against the keyframe is expected: this is a plain PD hold with no gravity
compensation, which the real controller has.

## The model

`models/unitree_go2/` is vendored from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(Apache-2.0; Unitree's mesh assets under their own licence — see `models/unitree_go2/LICENSE`).
12 torque motors, `home` keyframe, ~28 MB of meshes. Unmodified, so it can be re-pulled or updated
from upstream without merging.

## Before you run the bridge stage

Read the **simulator footgun** section in the repo README. Short version: `unitree_mujoco` speaks
the *same DDS as the real robot* — that is the point, and it is the hazard. Loopback interface,
non-zero domain ID, and don't power the dog during sim work. It is a legs-move hazard, not a brick
hazard; DDS cannot touch the firmware.

Also note **sport mode is not simulated** — the sim gives low-level joints only, because "walk at
0.3 m/s" lives in Unitree's closed-source onboard controller. That is what the walk stage's pretrained
policy is for.


## Walk stage — shipped 2026-08-21 (`o2_gait.py`)

**No pretrained Go2 policy exists.** Verified against the repos rather than assumed: `unitree_rl_gym`
ships policies for g1/h1/h1_2 and **not** go2; `mujoco_playground` has no go2 at all;
`unitree_rl_mjlab` has a go2 deploy config but no exported go2 policy. Training one is Track C, which
is the wrong trade for this dog — the real Go2 walks via a closed-source sport-mode controller we
never replace.

So the twin gets a **scripted trot driven by the same `(vx, vy, vyaw)` sport mode takes.** Everything
above the gait is then identical sim-to-real.

### IK is exact

`--ik-check` round-trips 1600 random foot targets through the IK and back through **MuJoCo's own
kinematics** (using the model as ground truth, so there is no second FK of mine to also get wrong).
Worst-case error **0.0000 mm**. Two bugs were found this way before any gait existed: an inverted hip
sign (isolated by testing against the home keyframe), and a constant 2.0000 mm residual that turned
out to be the foot sphere sitting 2 mm behind the calf axis — unmodelled geometry, not a math error.

### Measured, not asserted

| Parameter | Value | Why |
|---|---|---|
| `kp` / `kd` | 200 / 9 | At kp 60 he walked **backward** (−19%); the foot was measured lagging its command by **14.9 mm** in a 0.2 s swing. 120 → +27%, 200 → +55%. |
| `lift` | 0.11 m | 0.05 left mid-swing clearance at −6 mm (dragging). 0.11 gives **+4.7 mm** steady-state (re-measured after the phase-accumulator fix below). |
| `duty` | 0.6 | At lift 0.11, duty 0.5 spiked torque to **34.8 Nm**, over the 23.7 limit. 0.6 holds it at 19.8. |
| `period` | 0.5 s | ~2 Hz trot; swept against stiffness, little effect once kp was right. |
| `height` | 0.26 m | Body sags a constant ~2.6 cm below commanded under PD. |

### Speed calibration

Tracking was a systematic shortfall whose *ratio* drifted 0.50 → 0.79 across the range — because the
relationship is affine, not proportional. Inverted, so a caller asks for real m/s. **All three axes are
calibrated the same way, re-fitted against the current gait** (the first table was fitted before the
phase-accumulator fix and an independent verifier found its yaw row stale at −6.5%):

| axis | fit (actual = a·cmd + b) | R² | envelope | closed-loop error (3–4 points) |
|---|---|---|---|---|
| forward | `0.884·cmd − 0.063` | 0.999 | 0.074–0.471 m/s | +2.4 / −1.6 / +0.0 % |
| lateral | `0.852·cmd − 0.019` | 1.000 | 0.067–0.323 m/s | +1.3 / −1.0 / +0.1 % |
| yaw | `0.646·cmd − 0.045` | 0.999 | 0.091–0.477 rad/s | −3.9 / −1.3 / +0.9 % (0.15 / 0.30 / 0.45) |

### Negative directions — measured, not mirrored (2026-08-21)

Bill: *"we should probably calibrate that"* (backward). Symmetry had been assumed for all three
negative directions. It held for two and was **wrong for the third**:

| direction | fit | R² | envelope | closed-loop |
|---|---|---|---|---|
| right strafe | `0.852·cmd + 0.019` | 1.000 | 0.067–0.323 m/s | −0.8 / +0.3 % |
| clockwise | `0.655·cmd + 0.043` | 1.000 | 0.091–0.477 rad/s | −0.9 / +0.1 / +0.1 % |
| **backward** | `0.858·cmd − 0.020` | 0.9998 | **0.081–0.405 m/s** | −0.3 / +0.8 / −0.3 % |

Backward has a different slope from forward (0.858 vs 0.884) and its offset **flips sign**: the
gait's intrinsic backward drift — the deadband finding — adds to reverse commands and subtracts from
forward ones. Its **ceiling is set by the motor limit, not by symmetry**: 22.8 Nm at cmd −0.45
(0.405 m/s) but 26.3 Nm at −0.55, over the 23.7 limit. The fit excludes the over-limit points. Its
floor, 0.081 m/s at the deadband edge, is near 1:1 — so tolerance-sized reverse corrections are
feasible, which approach-and-park uses to back out of an overshoot.

Forward and lateral hold within ~2.5%; **yaw within 4%**, with the residual at the low end of its
envelope where the affine fit is weakest. The forward ceiling is torque, not stability (23.6 Nm of
23.7 at the top).

**Rule:** any change to the gait, the controller gains, or the deadband invalidates all three rows.
Re-fit with:

```
uv run --with "mujoco<3.12" --with numpy python -c "
import numpy as np, o2_gait as G
for name,cmds,mk,key in (('fwd',(0.15,0.30,0.45,0.60),lambda c:(c,0,0),'speed'),
                         ('lat',(0.10,0.20,0.30,0.40),lambda c:(0,c,0),'lat_speed'),
                         ('yaw',(0.20,0.40,0.60,0.80),lambda c:(0,0,c),'yaw_rate')):
    ys=[G.walk(5.0,mk(c))[key] for c in cmds]; a,b=np.polyfit(cmds,ys,1)
    print(name, round(a,3), round(b,3), round(min(ys),3), round(max(ys),3))"
```

### Zero command means stand, not trot-in-place

Every axis showed the same negative offset, which turned out to be one shared bias rather than three:
**cycling the gait at zero command drifts him backward at ~0.04 m/s** (−0.184 m over 5 s, −0.364 m over
10 s — dead linear). It is the residual of the swing-phase tracking lag measured at +10.1 mm in x.

A dog that creeps while "stopped" can never approach-and-park, so below the walking floor he now holds
the stance instead of stepping. The threshold is `SPEED_MIN` — the slowest speed he can actually
achieve — not a number picked for feel. **8 s at zero command: −0.007 m**, against −0.30 m before.

### Endurance — and a regression the independent re-verification caught

90 s of continuous trotting at cmd 0.408 (≈0.31 m/s realized): stayed up, **21.38 Nm peak**, zero IK failures, 4.7 mm
minimum swing clearance.

That number was briefly false. The first deadband implementation computed gait phase from absolute
`t`, so the instant the speed ramp crossed the floor the phase jumped from held stance to wherever
`t/period` landed — for the FR/RL pair that was mid-swing, a ~10 cm foot lift commanded in a single
2 ms step. An independent verifier re-running the endurance claim before the push measured a
**99.6 Nm** commanded spike at t = 0.18 s, 4.2× the motor limit, after this README already said 21.3.
The earlier 90 s run had been done *before* the deadband was added, and the post-change regression
re-ran IK, selftest and stand — but not endurance.

Fix: gait phase now **accumulates only while moving**, so every engage starts FL/RR at stance start
and FR/RL at swing start, both with the foot on the ground. Re-measured on the exact runs the verifier
used: 45 s and 90 s both 21.38 Nm. Lesson recorded: a behaviour change re-runs *every* claim that
depends on it, not the cheap ones.

## Bridge stage — LIVE 2026-08-21 (`bridge/`)

`unitree_mujoco` in WSL Ubuntu-24.04, publishing the **same DDS topics as the real dog.** Proof of
life from `bridge/listen.py`, a robot client pointed at the simulator:

```
listening on rt/lowstate  (domain 1, interface lo)
988 messages in 5.0s  (196 Hz)      <- one run; an independent re-run saw 1229 @ 246 Hz.
                                        Rate is host-load dependent; the band is ~200-250 Hz.
imu quat  [0.999, -0.0, -0.052, -0.0]
FR_hip -0.131  FR_thigh +1.226  FR_calf -2.724   ...
BRIDGE LIVE - this is robot-shaped data, from a simulator.
```

The cyclonedds startup line is the proof the isolation took effect **at the DDS layer**, not just in
a config file: `[1] ... selected interface "lo" is not multicast-capable` — domain 1, loopback.

Read the joint angles correctly: calf −2.724 on every leg is the knee *limit*, thighs 1.2–1.5 —
**the virtual dog is lying collapsed.** `unitree_mujoco` ships no controller; it is limp until a client
commands it. That is the sim==real contract doing exactly what it says, not a fault.

Built **without sudo**: gcc/g++/make were present, cmake came from pip into the venv, cyclonedds
0.10.5 built to `~/cyclonedds/install`. See `bridge/README.md` for the isolation guard and the two
boundary rules that cost three round trips to learn.

## Approach-and-park — the first behaviour (`o2_nav.py`, 2026-08-21)

Give him a point; he walks to it and stops inside a tolerance. The primitive under follow and
patrol, and the first thing that makes the calibration do real work.

**Design decisions, settled before code:**
- Holonomic proportional law: speed `d/T` toward the target, yaw `heading/T`, every axis through the
  calibrations. `T` measured by sweep, not picked.
- **The parking trap.** A proportional law meets the speed floor: below `SPEED_MIN` the deadband holds
  him, so he would stop `SPEED_MIN·T` short. Outside tolerance he creeps *at* the floor. Tolerance is
  derived from the floor: one gait cycle at minimum speed, `SPEED_MIN × period` = **3.7 cm**.
- Target behind him: turn first. Short and roughly straight back: **back up** — calibrated (below),
  capped at 0.30 m because backward's torque ceiling is lower.
- **The envelope is an ellipsoid, not a box.** Each axis was validated alone; a combined demand is
  scaled into the unit ball. Diagonal approaches get slower; nothing gets faster than was measured.

**What the first suite found, in order** — every one a discontinuity, every one measured:
1. 25–29 Nm on every park and **105 Nm** on the back-up: the gait *engaged* continuously (fixed
   earlier) but *disengaged* by snapping phase to 0 mid-stride — a foot in mid-air commanded to the
   ground in one step — and the controller flipped the sign of `vx` to reverse. Fixes: a **slew
   limiter** on the command stream at the rate the 1 s ramp already accepts (so fixed-command runs
   are provably unchanged), and **disengage only at an integer phase**, where all four feet are down.
2. 29.0 Nm on the diagonal-right approach only: full envelope demanded on all three axes at once
   during ramp-in. Fix: the ellipsoid envelope → 24.6.
3. The remaining 24.6, and the left/right asymmetry: a single transient ~0.3 s after engage, always
   on a **rear calf** — weight transfer onto the loaded rear stance leg when the other pair lifts.
   A first rule compared whole pairs and chose by the *front* feet; it made the left case worse
   (22.7 → 24.6), which is how the real rule was found: **the rear legs decide** which pair starts in
   stance. Symmetric demands are a tie, so fixed-command results are unchanged. → **22.7 both sides.**

4. **A bug the independent verifier caught before it shipped:** the slew limiter's rate constants
   were in *desired* units (`YAW_MAX` = 0.477/s) while the command stream is in *command* units, and
   calibrated commands exceed those near the top of every envelope (yaw cmd 0.766 for 0.45 rad/s). So
   the limiter bound during ramp-in on exactly the fixed commands the code comment claimed it never
   touched, degrading yaw to −7.1% at the top. Fixed by expressing the limit as the largest commands
   the calibration sweeps drove (`CMD_SLEW` = 0.60 / 0.40 / 0.80 per second). All six directions
   re-measured afterwards: worst fwd 2.4%, bwd 0.8%, left 1.3%, right 0.8%, ccw 3.9%, cw 0.9%.
5. With the limiter no longer (accidentally) slowing the controller, "ahead 1.5 m" rose to 24.5 Nm at
   t = 0.42 s — the first weight transfer, with the controller demanding full speed from t = 0. The
   lever is the **controller's engage ramp**, previously a picked 1 s. Swept on the full suite: 1.0 s →
   23.5 Nm, 1.5 s → 23.2, 2.0 s → 23.5. **RAMP_S = 1.5**, overriding the pre-stated "shortest that
   passes" for margin (2.1% vs 0.8%), on the record.

**Suite at T = 1.0, RAMP_S = 1.5 (PASS)** — final numbers, after rung 3 moved the cruise cap and the
soft floors into the ParkController and the ellipsoid onto the effective ceiling:

| target | settle | final | overshoot | path | torque |
|---|---|---|---|---|---|
| ahead 1.5 m | 6.1 s | 2.3 cm | 0 | ×1.12 | 22.5 |
| diag left (1, 1) | 6.1 s | 2.4 cm | 0 | ×1.10 | 22.6 |
| diag right (1, −1) | 6.1 s | 2.4 cm | 0 | ×1.10 | 22.6 |
| pure left 1.2 m | 6.2 s | 2.2 cm | 0 | ×1.09 | 21.5 |
| behind-left (−1, 0.5) | 8.1 s | 2.1 cm | 0 | ×1.15 | 21.4 |
| just behind 0.2 (backs up) | 1.9 s | 0.9 cm | 0 | ×1.06 | 19.0 |
| short 0.3 m | 2.7 s | 2.4 cm | 0 | ×1.29 | 20.5 |

7/7 parked, all upright, all finals ≤ 2.4 cm (pass bound 2×tol = 7.4 cm; tolerance itself 3.7 cm),
zero overshoot, all torques ≤ 22.7 of 23.7. Settle times rose ~1 s with the cruise cap; that is the
price of a margin that holds on long legs.
`scripts\O2 Spectator.bat park [x y]` watches one with the tracking camera and a red marker, holding
after the park until you close the window; `tour` runs them on a loop — park, dwell 2 s, next marker
relative to where he stands — for as long as the window is open.

## Follow — rung 2 (`o2_follow.py`, 2026-08-21)

Approach-and-park on a moving target. Bill: *"i'm particularly interested in the follow mode,
considering i dont have the remote he usually comes with."* The leader is a point he keeps a standoff
behind; where that point comes from on the real dog is `docs/FOLLOW-OPTIONS-2026-08-21.md`. Here the
controller sees only the leader's *position* each step — velocity is estimated by finite difference,
the way a tracker would hand it over.

**Derived, not picked:**
- **Standoff** = nose (0.340 m, from `go2.xml`) + leader radius (0.15, a stated assumption) + 2×TOL = **56.4 cm**;
  **safe-min** = nose + radius = **49.0 cm** — he must never put his nose inside the leader.
- **Dynamic standoff** = standoff + v_leader × **LAG_90**, where LAG_90 = **1.22 s** is the controller's
  *own* response to a leader speed step, measured **with the dynamic standoff disabled** (leader 0 →
  0.25 m/s from a parked follow: 50% at +0.90 s, 90% at +1.22 s). It has to be measured that way: with
  the dynamic standoff in the loop the follow point recedes as the leader speeds up, so the measured lag
  depends on LAG_90 itself — a first figure of 1.00 s predated a later fix, a second of 1.52 s was taken
  with 1.00 in effect, and with 1.52 in effect the same test gave 2.18 s; it never converges. The
  independent verifier caught the self-reference. 1.22 s is a property of the controller, not of the
  constant.
- **Cruise cap 0.332 m/s** (cmd 0.45): with everything else fixed, every scenario peaked at the same
  24.1 Nm cruising at the envelope ceiling with a 3 cm/s lateral trim — so the corrections a follower
  always makes cost +1.0 Nm over steady state, and the cap is the largest measured command whose steady
  torque + 1.0 stays under 23.7. A leader above it is uncatchable by design.

**What building it found, in order** — each measured, each fixed at the cause:
1. **Feed-forward is not optional** — measured off on the final build: L-turn 11.1 cm mean and stop-and-go
   12.9 cm, both failing the 7.4 cm bound; the `v·T` lag the design note predicted.
2. Follow point placed *behind the leader along its heading* jumps 90° at a corner (36 cm separation).
   → on the dog→leader line: continuous.
3. Feed-forward added after the ellipsoid and outside the engage ramp → combined demand left the
   validated envelope. → ramped, and the ellipsoid applied to the sum.
4. A symmetric acceleration limit made separation *worse* (22.8 cm) by throttling braking. → asymmetric:
   magnitude growth limited, braking free. (Braking itself was then measured harmless: 20.6 Nm from 0.40 m/s.)
5. **Parking behind a moving leader**: on catch-up he declared "parked," stopped dead while the leader
   walked on, re-engaged 7 cm later — 28 Nm at `cmd = (0,0,0)`. → never park behind a moving leader;
   arriving means *match velocity*.
6. Feed-forward faithfully asked for reverse + max yaw after a corner (27 Nm). → it fades with the
   cosine of misalignment and never asks for reverse.
7. Resuming from a stopped leader stepped the dog into motion unramped (27.5 Nm). → any start from rest
   ramps the *whole* output.
8. **Bang-bang at the calibration floor**: tiny lateral/yaw corrections were clamped *up* to the floor
   command and flipped sign every sample at 8 Hz. → sub-floor corrections commanded proportionally while
   already walking; the floor only matters for starting.
9. Run length now derives from the path — a fixed 30 s was scoring the square mid-leg.
10. `T_yaw` = 5.0 for follow (a holonomic body need not yaw to track): halves the worst corner lag (55 → 31 cm).

**Suite (PASS):**

| scenario | caught | mean err | max err | min sep | torque | |
|---|---|---|---|---|---|---|
| straight 0.25 | 6.7 s | 2.5 cm | 11.1 | 58.7 | 23.0 | |
| L-turn left 0.25 | 6.7 s | 6.3 cm | 15.6 | 58.8 | 23.0 | |
| square 0.15 | 4.0 s | 4.7 cm | 10.3 | 58.6 | 22.9 | |
| stop-and-go 0.25 | 7.7 s | 4.5 cm | 14.3 | 58.5 | 23.0 | |
| square 0.25 | 6.7 s | 15.1 cm | 46.0 | 58.2 | 23.0 | stress: 0.08 m/s headroom, reported not required |
| straight 0.35 | 15.0 s* | 3.6 cm | 7.4 | 58.6 | 22.9 | above the cruise cap; *caught at 15.0 s absolute, i.e. only once the leader has stopped at its endpoint |
| leader too fast 0.60 | — | — | — | 120 | 22.8 | LOST, expected |

(Final numbers at LAG_90 = 1.22 s, shared cruise cap and soft floors, ellipsoid on the effective ceiling.)

Pass = caught, never lost, upright, min separation ≥ 49 cm, mean error ≤ 7.4 cm, torque ≤ 23.7.
`scripts\O2 Spectator.bat follow [scenario]` watches it with the tracking camera; the red marker is the leader.

**What transfers and what doesn't.** The logic — standoff, dynamic standoff, feed-forward with
alignment, never-park-while-moving, ramp-from-rest, soft floors — is the real dog's controller. The
*numbers* are the twin's: its gait cruises at 0.33 m/s where sport mode walks at over 1 m/s, so the
headroom that limits the 0.25 square here is not a property of the real Ø2-02.


## Patrol — rung 3 (`o2_patrol.py`, 2026-08-21)

A world-frame route of waypoints; approach-and-park at each, dwell 2 s, loop. Scored on every waypoint
reached, park error, and **repeatability** — the whole patrol run twice must reproduce exactly (a first
version compared lap 2 to lap 1; they legitimately differ because lap 2 starts at the arrival heading).

| route | waypoints | max park err | laps | torque |
|---|---|---|---|---|
| triangle (1.5,0)→(0.75,1.3)→(0,0) ×2 | 6/6 | 3.7 cm | 26.4 / 29.0 s | 22.7 |
| corridor out-and-back 2.5 m ×2 | 4/4 | 3.7 cm | 23.9 / 27.5 s | 22.6 |
| room square 2 m ×1 | 4/4 | 3.7 cm | 39.3 s | 22.7 |

**What the simplest rung found, in the rungs below it.** Patrol is composition — and long,
world-frame legs are a regime the park suite's short legs never reached:
1. **Corridor 27.7 Nm**: a 180° turn in place from a parked stop — the ParkController's engage ramp
   covered translation only. Now yaw ramps too.
2. **Corridor 25.3 / room-square 26.8 Nm** at cruise: the same hard-floor bang-bang and uncapped ceiling
   that follow had already fixed *for itself*. The ParkController was the flaw one level down. **The
   cruise cap and the soft floors moved into `o2_nav.py`** — one definition, every behaviour.
3. That exposed a **latent backward-floor bug**: `BWD_MIN` 0.081 m/s inverted to a command of 0.071,
   below the gait's engage deadband (0.074). Backing up at the floor had only ever worked because the
   hard lateral floor injected a spurious 0.14 command. Now 0.084 m/s — the floor maps to a command the
   gait engages on. Approach-and-park's back-up case parks at 0.9 cm instead of stalling at 4.
4. **Triangle 24.2 Nm**: the demand ellipsoid normalised forward by `SPEED_MAX` while `V_CRUISE` had
   become the real ceiling, so a demand *at* the cap looked like 70% of the axis with room for yaw and
   lateral on top. Now normalised by the effective ceiling, in both places it is computed.

After each of those, rungs 1 and 2 were re-run and re-passed. `scripts\O2 Spectator.bat patrol [route]`.

## Obstacle stop — rung 4 (`o2_obstacle.py`, `o2_world.py`, 2026-08-21)

Not a behaviour — a **governor**. It wraps any controller (park, follow, patrol) through a `governor`
hook and scales the desired command before calibration, so every rung above gets it for free.
Bill chose ground truth first, rays second; it was built so the second is a swap of one function.

**Derived, not picked:** footprint = a disc of the nose radius, 0.340 m (conservative sideways, but it
makes turning in place beside a wall safe by construction); braking `a = v²/2d = 0.48 m/s²` from the
measured 16.6 cm stop at 0.40 m/s; allowed speed toward an obstacle `√(2·a·clearance)`, zero inside
one tolerance (3.7 cm) of the footprint. **Contact is measured from MuJoCo's contact list**, not
inferred from the geometry the governor uses.

**Clearance is a function, two implementations:** `TruthClearance` (the boxes, an answer key) and
`RayClearance` — nine MuJoCo ray casts in a ±20° fan from the LiDAR position, the dog's own geoms
excluded, projected onto the motion direction. Obstacles are real collision boxes written into a
generated scene beside `scene.xml` (an included model's meshes resolve relative to the top-level file).

| scenario | expect | ground truth | LiDAR rays |
|---|---|---|---|
| wall ahead (park target beyond it) | stop | stopped 36.0 cm from the surface, 0 contacts | 36.1 cm, 0 contacts |
| box on the patrol route | stop | 36.1 cm, 0 contacts | 36.2 cm, 0 contacts |
| wall beside the path | reach | reached, never slowed | reached; fan saw it at 154 cm, never slowed |
| 1.0 m gap (footprint 0.68 m) | reach | reached | reached; edges seen at 100 cm |
| leader walks behind a wall | stop | stopped 36.0 cm, 0 contacts | 36.2 cm, 0 contacts |

Both suites **PASS**, every torque ≤ 23.0. The stop distance is footprint + margin = 37.7 cm by
construction; he holds at ~36 cm — the last 2 cm is the creep at the speed floor before the governor
zeroes him. `scripts\O2 Spectator.bat obstacle [rays | scenario]`.

**What transfers:** the governor and the ray-based clearance are the real dog's shape — the L2 gives
a point cloud, the governor wants the nearest return along the motion direction. What does not
transfer is the ray model's cleanliness: the real cloud has noise, the floor, and his own legs in it.

## Obstacle avoidance — rung 5 (`o2_avoid.py`, 2026-08-22)

Going around, with the stop governor underneath as the safety floor. A local steering layer, not a
planner: each step, candidate headings every 10° out to ±100° from the target direction (the
perpendicular plus one step, so "along the wall" is always a candidate); a heading is feasible if its
corridor clears stopping distance + footprint with one tolerance of extra width, *and* so do its ±10°
neighbours (a 30° clear cone); the side with more room is committed to until the straight line clears.
The winner becomes a **carrot** at the lookahead (stopping distance at cruise + nose = 0.455 m) that
rung 1's ParkController drives to — so parking is untouched. The shared asymmetric acceleration limiter
sits on the output (it took a 25.7 Nm carrot-snap on a patrol leg to 23.6).

**Suite (rays = the real dog's shape):**

| scenario | expect | ground truth | LiDAR rays |
|---|---|---|---|
| wall with a way round | reach | reached 19.9 s, 0 contacts, 23.1 Nm | reached 19.9 s, 0 contacts, 23.1 |
| box on a patrol route | reach | reached, 0 contacts, 22.6 | reached, 0 contacts, 23.6 |
| corridor with a box | reach | reached 14.4 s, 0 contacts, 22.6 | reached, 0 contacts, 22.6 |
| two boxes staggered | reach | reached 15.6 s, 0 contacts, **25.3 Nm** | reached 15.7 s, 0 contacts, 22.6 |
| U-trap, no map | blocked | blocked, 0 contacts | blocked, 0 contacts |

**Rays: SUITE PASS. Truth: one torque row over the limit**, zero contacts. Traced: no governor
event in either run; a single steering transient in second 5 of the truth run where the two clearance
sources gave a slightly different heading sequence past the first box. Left as a documented open
item rather than tuned away: the version that transfers passes, and the physics is clean in both.

**What rung 5 found, each measured (some of them the hard way):**
1. An angular fan only sees lateral intrusions closer than `hw·tan 20°` = 12 cm — avoidance reached
   its targets *through* walls (2233 contact steps). → parallel-ray corridor across the body width.
2. A disc footprint of the nose radius blocked gaps he fits and reported "penetration" on boxes passed
   16 cm clear. → the corridor width is the body rectangle's support function (nose 0.340, half-width
   0.212 = foot reach + half a strafing stride).
3. Ties between +k and −k candidates flipped every step — 20 s of dithering at a wall. → committed side.
4. Headings that *just* cleared a corner grazed it once the body turned. → the clear-cone rule.
5. Steering margin: a 3° difference between carrot heading and realised motion flipped a lane 3 cm
   from a box face. → one tolerance of extra corridor width for steering only.
6. Rejected by the physics, kept on the record: treating rays that start inside an obstacle as
   "alongside, not blocking" (contacts in every scenario); exact per-lane front-edge ray starts
   (pivoting beside a wall: 419 contacts — forward rays cannot see a rotating side); a yaw guard on top
   of that (713); slewing the steering heading at YAW_MAX (too slow to corner — three targets lost).

`scripts\O2 Spectator.bat avoid [rays | scenario]`.
