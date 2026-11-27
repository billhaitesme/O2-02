"""TwinBody — the Body contract, driven by the MuJoCo twin.

The same five verbs as StubBody, but `move()` actually walks a dog: the twin's measured trot,
the calibrated velocity fits, and the obstacle governor, all of which are already proven
(sim/README.md). Nothing above `Body` changes — the agent, the registry, the gates and the
watchdog are identical whether the verbs print or walk. That is the point of the contract.

SAFETY: this is still **not** a transport to the real robot. It drives `sim/o2_gait.py` in
process, on Windows, with no DDS and no network — the same isolation StubBody has. The real-dog
body arrives later behind these same verbs.

WHY A THREAD: the twin's `walk()` owns a loop (and, when watched, a viewer window). The agent
must stay responsive — the mind is still talking, the watchdog is still counting — so a motion
runs on a worker thread and the verbs return immediately. `state().moving` is what the agent's
watchdog reads to decide whether a silent mind is dangerous, so it must be true for exactly as
long as the legs are actually moving.

The governor is NOT optional here. Every locomotion verb wraps its controller in
ObstacleGovernor, so "the mind asked for something dumb" and "the operator approved something
dumb" both still stop at a wall. Approval gates intent; the governor gates physics.
"""
from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional

from .body import Body, BodyEvent, BodyState, POSTURES, SOUNDS

REPO = Path(__file__).resolve().parents[2]
SIM = REPO / "sim"
if str(SIM) not in sys.path:
    sys.path.insert(0, str(SIM))


def _sim():
    """Import the twin lazily: `import o2` must not require mujoco/numpy to be installed."""
    import o2_gait as G
    from o2_avoid import AvoidController
    from o2_nav import ParkController
    from o2_obstacle import ObstacleGovernor
    from o2_patrol import PatrolController
    from o2_follow import FollowController, Leader
    from o2_world import RayClearance, TruthClearance, World
    return (G, ParkController, ObstacleGovernor, PatrolController,
            RayClearance, TruthClearance, World, AvoidController,
            FollowController, Leader)


class FixedCmd:
    """A controller that just holds a command for `duration`, then declares itself done.
    Wraps the same governor hook the real controllers use, so obstacle stopping applies to a
    blind 'walk forward' exactly as it does to a park."""

    def __init__(self, vx, vy, vyaw, duration, governor=None):
        self.v = (float(vx), float(vy), float(vyaw))
        self.duration = float(duration)
        self.governor = governor
        self.done = False

    def __call__(self, t, pose):
        if t >= self.duration:
            self.done = True
            return (0.0, 0.0, 0.0)
        vx, vy, w = self.v
        if self.governor is not None:
            vx, vy, w = self.governor(t, pose, vx, vy, w)
        return (vx, vy, w)


class TwinBody(Body):
    """A dog made of physics. Same verbs, same events, same watchdog contract."""

    name = "twin"

    def __init__(self, sink: Optional[Callable[[BodyEvent], None]] = None,
                 view: bool = False, world=None, voice=None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._state = BodyState()
        self._clock = clock
        self.events: List[BodyEvent] = []
        self._sink = sink
        self.view = view                      # spectator window (Bill watches = QA)
        self.world = world                    # optional o2_world.World with obstacles
        self.voice = voice                    # optional o2.voice.Voice — renders speech to wav
        self._thread: Optional[threading.Thread] = None
        self._session = None                  # owned by the worker thread, touched nowhere else
        self._queue = []                      # pending motions
        self._holding = None                  # a posture to keep holding when idle
        self._lock = threading.Lock()
        self._ready = threading.Event()       # the twin (and its window) is up
        self._idle = threading.Event()        # no motion in flight
        self._idle.set()
        self._shutdown = threading.Event()
        self.pose = (0.0, 0.0, 0.0)           # last known world pose, updated as he moves
        self.last_run = None                  # the twin's own metrics dict from the last motion
        self._places = None                   # named locations, lazily loaded from disk
        self._pending_face = None             # body_block turns to face after arriving
        # A spectator window that only appears once he moves is not a spectator window - Bill's
        # rule is that it is up from the START of a session, unprompted. Building the Session
        # lazily left him staring at a text terminal, so a watched body comes up immediately.
        # Headless stays lazy: an idle loop that nobody can see is just a CPU burning.
        if self.view:
            self.start()

    # -- internals -------------------------------------------------------------
    def _emit(self, verb: str, detail: str) -> None:
        ev = BodyEvent(self._clock(), verb, detail)
        self.events.append(ev)
        if self._sink:
            self._sink(ev)

    def _busy(self) -> bool:
        return self._state.moving or bool(self._queue)

    def _sensing(self):
        """One clearance source shared by the planner and the governor — the arrangement rung 5
        was verified with. Ground truth when a world is known; LiDAR rays otherwise."""
        _, _, ObstacleGovernor, _, RayClearance, TruthClearance, _, _, _, _ = _sim()
        clearance = TruthClearance(self.world) if self.world is not None else RayClearance()
        return clearance, ObstacleGovernor(clearance)

    def _governor(self):
        return self._sensing()[1]

    # -- the persistent session ------------------------------------------------
    #
    # ONE dog, ONE room, ONE window, for the life of the console. The first version built a
    # fresh world per command, which meant the spectator window did not exist until he first
    # moved, flashed shut when he stopped, and TELEPORTED HIM BACK TO THE ORIGIN between
    # commands. A conversation with a body cannot work that way: "go to the crate" then "come
    # back" has to start from where he actually is. So a worker thread owns a Session and runs
    # every command inside it, holding the stance (and pumping the window) when idle.
    #
    # The viewer is created ON the worker thread and only ever touched there: MuJoCo's passive
    # viewer is not thread-safe, and the console keeps typing while he walks.
    def _worker(self):
        G, *_ = _sim()
        scene = self.world.scene_path() if self.world is not None else None
        try:
            self._session = G.Session(scene=scene, view=self.view)
        except Exception as e:
            self._emit("refused", f"could not open the twin: {type(e).__name__}: {e}")
            self._ready.set()
            return
        self._ready.set()
        while not self._shutdown.is_set():
            if self._session.viewer is not None and not self._session.alive():
                self._emit("park", "spectator window closed")     # he closed it: stop the twin
                break
            job = None
            with self._lock:
                if self._queue:
                    job = self._queue.pop(0)
            if job is None:
                # Nothing queued and nothing running: he is genuinely idle. Setting it HERE covers
                # every kind of job - poses and sport animations too, not just controller runs -
                # which the per-branch version did not, so wait() hung forever on a posture.
                with self._lock:
                    really_idle = not self._queue and not self._state.moving
                if really_idle:
                    self._idle.set()
                # Once he has SETTLED, stop integrating entirely and just pump the window: a
                # still dog costs 4% of a core instead of 50%. While he is still settling we
                # keep stepping so he actually comes to rest (and so a pose is really held).
                if self._session.settled():
                    self._session.rest(0.05)
                elif self._holding is not None:
                    G.hold_pose(0.20, self._holding, self._session, ramp=0.0,
                                abort=G._NO_ABORT)   # stay sat/lying, do not stand back up
                else:
                    self._session.idle(0.20)      # hold the stance, keep the window breathing
                continue
            self._session.abort.clear()       # a previous STOP must not kill the next command
            if job[0] == "damp":
                self._holding = None          # stop holding a pose: motors slack
                self._state.posture = "damp"
                self._emit("posture", "asleep (motors slack)")
                continue
            if job[0] == "pose":
                _, name, target, seconds, hold_after = job
                self._state.moving = True
                try:
                    v = G.hold_pose(seconds, target, self._session)
                    self.last_run = v
                    self._state.posture = name
                    detail = (f"{name}: height {v['settled_height']:.3f} m, "
                              f"roll {v['roll']:.1f}° pitch {v['pitch']:.1f}°, "
                              f"peak {v['max_torque']:.1f} Nm")
                    if v["fell"]:
                        detail += "  [FELL]"
                    self._emit("posture", detail)
                except Exception as e:
                    self._emit("refused", f"posture {name} failed: {type(e).__name__}: {e}")
                finally:
                    self._state.moving = False
                # A posture is a place to STAY. Keep holding it instead of falling back to the
                # idle stance, which would silently stand him up again a quarter-second later.
                self._holding = target
                continue
            _, ctl, seconds, label, marker, gov = job
            self._state.posture, self._state.moving = "stand", True
            self._holding = None
            try:
                # walk() hands the physics over via ctl.attach. Only supply one if the controller
                # has not already got its own: AvoidController.attach wires the clearance AND the
                # governor, and the patrol path sets a combined attach — clobbering either leaves
                # a ray sensor with no model and every clearance reading inf.
                if gov is not None and getattr(ctl, "attach", None) is None:
                    ctl.attach = gov.attach
                v = G.walk(seconds, ctl, marker=marker, session=self._session)
                self.last_run = v
                x, y, yaw = v["traj"][-1][1], v["traj"][-1][2], v["traj"][-1][3]
                self.pose = (x, y, yaw)
                detail = (f"{label}: moved to ({x:+.2f}, {y:+.2f}) yaw {math.degrees(yaw):+.0f}°, "
                          f"peak {v['max_torque']:.1f} Nm")
                if gov is not None and gov.blocked:
                    detail += "  [STOPPED by obstacle]"
                if v["fell"]:
                    detail += "  [FELL]"
                self._emit("moved", detail)
                # body_block finishes by turning to face what it interposed against
                pend = getattr(self, "_pending_face", None)
                if pend is not None:
                    self._pending_face = None
                    self.face(pend[0], pend[1])
            except Exception as e:                # a physics failure must not kill the agent
                self._emit("refused", f"{label} failed: {type(e).__name__}: {e}")
            finally:
                self._state.moving = False
                self._idle.set()
        self._session.close()

    def start(self, timeout: float = 60.0) -> bool:
        """Bring the twin up (and the window with it) before anyone asks him to move."""
        if self._thread is None:
            self._shutdown.clear()
            self._idle.set()
            self._thread = threading.Thread(target=self._worker, name="twin", daemon=True)
            self._thread.start()
        return self._ready.wait(timeout)

    def close(self) -> None:
        self._shutdown.set()
        if self._thread is not None:
            self._thread.join(10.0)
            self._thread = None

    def _run_controller(self, ctl, seconds, label, marker=None):
        """Queue a motion for the session thread; the verb returns at once."""
        if self._state.moving or (self._queue and not self._idle.is_set()):
            self._emit("refused", f"{label}: already moving")
            return
        self.start()
        G, *_ = _sim()
        gov = getattr(ctl, "governor", None)
        self._idle.clear()
        with self._lock:
            # STAND UP FIRST. A trot commanded from a folded posture is a lurch: measured
            # 2026-08-23 from Bill's own log, walking out of `sit` peaked at 176.9 Nm, out of
            # `lie` 178.1 Nm and he fell, against a 23.7 Nm motor limit — the gait's first swing
            # tries to drag a body sitting on its hocks. Standing is not a courtesy here, it is
            # what keeps the first stride inside the motors, and it is what the real dog does
            # (damp → tuck → extend) before it will walk at all.
            if self._state.posture != "stand":
                self._queue.append(("pose", "stand", G.POSE["stand"], 1.5, False))
            self._queue.append(("move", ctl, seconds, label, marker, gov))

    # -- senses ------------------------------------------------------------------
    # He had no idea where he was or what was near him. Everything he said about his surroundings
    # was therefore invented ("the ball is located", "I am circling the cube"), because the only
    # thing reaching the mind was the words Bill typed. The governor has known the geometry all
    # along - it just never told anybody. This exposes it.
    #
    # Computed from the WORLD, not from MuJoCo, deliberately: ray casts would have to touch
    # model/data while the worker thread is stepping physics, and the twin's viewer is already
    # proof that sharing MuJoCo across threads ends badly. On the real dog this same dict comes
    # from the L2 LiDAR and the IMU, and nothing above it changes.
    HEADINGS = (("ahead", 0.0), ("front-left", 45.0), ("left", 90.0), ("rear-left", 135.0),
                ("behind", 180.0), ("rear-right", -135.0), ("right", -90.0),
                ("front-right", -45.0))

    def senses(self) -> dict:
        """Where he is, how he is sitting, and what is around him."""
        x, y, yaw = self.pose
        out = {"x": round(x, 2), "y": round(y, 2), "facing_deg": round(math.degrees(yaw)),
               "posture": self._state.posture, "moving": self._state.moving,
               "places": sorted(self.places()), "clear": {}}
        run = self.last_run or {}
        if run:
            out["height"] = round(float(run.get("settled_height", run.get("height", 0.0))), 3)
            out["last_peak_torque"] = round(float(run.get("max_torque", 0.0)), 1)
        if self.world is None:
            return out
        _, _, _, _, _, TruthClearance, _, _, _, _ = _sim()
        clear = TruthClearance(self.world)
        for name, rel in self.HEADINGS:
            a = yaw + math.radians(rel)
            d = clear((x, y, yaw), (math.cos(a), math.sin(a)))
            out["clear"][name] = round(min(d, 9.99), 2) if d != float("inf") else None
        near = min(((v, k) for k, v in out["clear"].items() if v is not None), default=None)
        if near:
            out["nearest"] = {"what": near[1], "metres": near[0]}
        return out

    def sense_line(self) -> str:
        """The same thing in one short sentence, for the mind to read each turn."""
        s = self.senses()
        bits = [f"at ({s['x']:+.1f},{s['y']:+.1f}) facing {s['facing_deg']:+d} deg, {s['posture']}"]
        c = s.get("clear") or {}
        seen = [f"{k} {v:.1f}m" for k, v in c.items() if v is not None and v < 3.0]
        bits.append("obstacles: " + (", ".join(seen) if seen else "nothing within 3 m"))
        if s["places"]:
            bits.append("places you know: " + ", ".join(s["places"]))
        return "; ".join(bits)

    # -- facing and interposing --------------------------------------------------
    def face(self, x: float, y: float) -> None:
        """Turn on the spot until he is pointing at a place. The building block for aiming
        anything - a camera later, and right now the front of the dog."""
        px, py, yaw = self.pose
        want = math.atan2(float(y) - py, float(x) - px)
        d = math.degrees((want - yaw + math.pi) % (2 * math.pi) - math.pi)
        if abs(d) > 4.0:
            self.turn_by(d)

    def body_block(self, threat, protect=(0.0, 0.0), standoff: float = 0.8) -> None:
        """Put himself between something and someone, facing the something.

        DIRECTED, not autonomous: Bill points at the threat and says who to protect (Bill,
        2026-08-23 - "me present and directing him for starters"). An autonomous defence mode
        that picks its own threats is a later job and, in his words, "will require a good deal of
        scrutiny", so it is deliberately not built here.

        Geometry: stand on the line from the protected point toward the threat, `standoff` metres
        out from the person - close enough to be in the way, far enough not to be stood on - then
        turn to face the threat.
        """
        tx, ty = self._point(threat)
        px, py = self._point(protect)
        dx, dy = tx - px, ty - py
        n = math.hypot(dx, dy)
        if n < 1e-6:
            self._emit("refused", "the threat and the person are in the same place")
            return
        d = min(float(standoff), n * 0.5)          # never past the halfway line
        bx, by = px + dx / n * d, py + dy / n * d
        self.go_to(bx, by, seconds=45.0)
        self._pending_face = (tx, ty)              # turn to face it once he has arrived

    def _point(self, spot):
        """A place name, or an (x, y) pair."""
        if isinstance(spot, str):
            p = self.places().get(spot.strip().lower())
            if p is None:
                return self.pose[0], self.pose[1]
            return float(p[0]), float(p[1])
        return float(spot[0]), float(spot[1])

    def rear_strike(self, beats: int = 3, push: float = 2.0, beat: float = 0.13) -> None:
        """Rear onto the hind legs and flail the front ones - Bill's horse move.

        TRANSIENT, on purpose. Holding a rear needs the hind feet to keep stepping under a centre
        of mass that has moved behind them, which is bipedal balance - and is exactly why the
        vendor's version is called WalkUpright: it walks BECAUSE stepping is how you stay up.
        Measured attempts to hold it statically all settled back at ~20 deg with the tail on the
        floor, which is a sit, not a rear.

        A defensive move does not need holding. Measured at these defaults: peak pitch 45.5 deg,
        front paw to 0.460 m at 4.48 m/s, roll 0.1 deg, lands on its feet, and NO actuator
        exceeds its own limit. The legs alternate, which is what makes it read as a flail rather
        than a hop.
        """
        G, *_ = _sim()
        crouch, stand = G.POSE["crouch"], G.POSE["stand"]
        p_push = list(crouch)
        for i in (0, 1):
            p_push[3 * i + 1] += push
            p_push[3 * i + 2] += push * 0.8

        def flail(alt):
            q = list(crouch)
            for i in (0, 1):
                sgn = 1.0 if (i == 0) == alt else -1.0
                q[3 * i + 1] -= 1.30 + 0.35 * sgn
                q[3 * i + 2] -= 0.55 - 0.30 * sgn
            for leg in (2, 3):
                q[3 * leg + 1] += 0.35        # hind gathers to keep the pitch up
            return q

        frames = [(crouch, 0.9, 0.6), (p_push, 0.26, 0.06)]
        for b in range(max(1, int(beats)) * 2):
            frames.append((flail(b % 2 == 0), float(beat), float(beat) * 0.3))
        frames += [(crouch, 0.45, 0.25), (stand, 0.8, 0.5)]
        self._anim(frames, "rear and strike")

    # -- named places ----------------------------------------------------------
    # "if i can geo-tag a location, he should be able to get there" (Bill, 2026-08-23). A place is
    # just a remembered pose, so HOME is not special - it is whichever spot he was standing on when
    # you named it home. Kept on disk so the names survive a restart; on the real dog the same
    # table holds real-world coordinates and nothing above it changes.
    def _places_path(self):
        return REPO / "out" / "places.json"

    def places(self) -> dict:
        if self._places is None:
            import json
            try:
                self._places = json.loads(self._places_path().read_text(encoding="utf-8"))
            except (OSError, ValueError):
                self._places = {}
        return self._places

    def remember(self, name: str) -> None:
        """Tag where he is standing RIGHT NOW with a name."""
        import json
        key = (name or "").strip().lower()
        if not key:
            self._emit("refused", "a place needs a name")
            return
        x, y, _yaw = self.pose
        self.places()[key] = [round(float(x), 3), round(float(y), 3)]
        try:
            self._places_path().parent.mkdir(parents=True, exist_ok=True)
            self._places_path().write_text(json.dumps(self._places, indent=2), encoding="utf-8")
        except OSError as e:
            self._emit("refused", f"could not save places: {e}")
            return
        self._emit("remember", f"{key} = ({x:+.2f}, {y:+.2f})")

    def forget(self, name: str) -> None:
        import json
        key = (name or "").strip().lower()
        if self.places().pop(key, None) is None:
            self._emit("refused", f"no place called {key!r}")
            return
        try:
            self._places_path().write_text(json.dumps(self._places, indent=2), encoding="utf-8")
        except OSError:
            pass
        self._emit("remember", f"forgot {key}")

    def go_to_place(self, name: str, seconds: float = 60.0) -> None:
        """Walk to a place he was told the name of."""
        key = (name or "").strip().lower()
        spot = self.places().get(key)
        if spot is None:
            known = ", ".join(sorted(self.places())) or "nowhere yet"
            self._emit("refused", f"no place called {key!r} - he knows: {known}")
            return
        self.go_to(spot[0], spot[1], seconds=seconds)

    # -- sport mode, approximated ------------------------------------------------
    # Bill: "cant you feign a sport mode, take it out of trot". Yes, for the ones that are pose
    # work rather than acrobatics. These are APPROXIMATIONS animated from the same PD pose engine
    # the postures use - they are not Unitree's controller and they do not pretend to be, but they
    # show the shape of the behaviour so the rest of the stack (gates, mind, sequencing) can be
    # built and watched now. The ballistic ones - flips, real jumps, rearing onto the hind legs -
    # need a dynamic controller and are still refused honestly.
    def _anim(self, frames, label):
        """Queue a sequence of (pose, seconds, ramp) as one behaviour."""
        G, *_ = _sim()
        self.start()
        self._idle.clear()      # queued work means busy: without this wait() returns at once
        with self._lock:
            for pose, secs, ramp in frames:
                self._queue.append(("pose", label, pose, secs, True))
        self._emit("sport", f"{label} (approximated in sim)")

    def sport(self, method: str, **kwargs) -> None:
        G, *_ = _sim()
        P = G.POSE
        def leg(base, dthigh=0.0, dcalf=0.0, which=(0,)):
            q = list(base)
            for i in which:
                q[3 * i + 1] += dthigh
                q[3 * i + 2] += dcalf
            return q
        stand, sit, crouch, tall = P["stand"], P["sit"], P["crouch"], P["tall"]

        if method == "Hello":                       # sit up and wave a front paw
            wave = leg(sit, -0.55, 0.65, (0,))
            self._anim([(sit, 1.6, 1.0)] + [(wave, 0.34, 0.18), (sit, 0.34, 0.18)] * 3,
                       "hello"); return
        if method == "Scrape":                      # paw at the ground, one leg
            dig = leg(stand, -0.30, 0.40, (0,))
            self._anim([(stand, 0.8, 0.6)] + [(dig, 0.26, 0.14), (stand, 0.26, 0.14)] * 4,
                       "scrape"); return
        if method == "Dance1":                      # a shape, not a dance, but it reads as one
            lean_l = leg(leg(stand, -0.18, 0.0, (0, 2)), 0.18, 0.0, (1, 3))
            lean_r = leg(leg(stand, 0.18, 0.0, (0, 2)), -0.18, 0.0, (1, 3))
            self._anim([(crouch, 0.7, 0.5), (tall, 0.7, 0.5),
                        (lean_l, 0.5, 0.3), (lean_r, 0.5, 0.3),
                        (lean_l, 0.5, 0.3), (lean_r, 0.5, 0.3), (stand, 0.8, 0.5)],
                       "dance"); return
        if method == "Heart":
            self._anim([(sit, 1.4, 1.0), (leg(sit, -0.5, 0.6, (0, 1)), 1.2, 0.7), (sit, 1.0, 0.6)],
                       "heart"); return
        if method == "Euler":                       # tilt the body without stepping
            pitch = float(kwargs.get("pitch", 0.0)); roll = float(kwargs.get("roll", 0.0))
            q = list(stand)
            for i in (0, 1):                        # front pair
                q[3 * i + 1] += pitch * 0.6
            for i in (2, 3):                        # rear pair
                q[3 * i + 1] -= pitch * 0.6
            for i in (0, 2):                        # left side
                q[3 * i + 1] += roll * 0.4
            for i in (1, 3):                        # right side
                q[3 * i + 1] -= roll * 0.4
            self._anim([(q, 1.6, 0.9)], f"body tilt pitch={pitch:+.2f} roll={roll:+.2f}"); return
        if method == "Stretch":
            self._anim([(P["stretch"], 2.0, 1.2), (stand, 1.2, 0.8)], "stretch"); return
        if method == "RecoveryStand":               # whatever he is in, get back on his feet
            self._anim([(P["lie"], 1.2, 0.8), (crouch, 1.0, 0.7), (stand, 1.4, 0.9)],
                       "recover"); return
        if method == "FrontPounce":                 # the lunge is a real, measured burst
            self.lunge(float(kwargs.get("distance", 0.7))); return
        if method == "TrotRun":
            self.move(0.60, 0.0, 0.0, float(kwargs.get("duration", 4.0))); return

        # Ballistic: flips, real jumps, rearing onto the hind legs. A static pose cannot do these -
        # measured 2026-08-23, every rear-up candidate either barely tilted (12 deg) or collapsed
        # with the nose LOWER than it started and 36-40 Nm of strain. They need a dynamic
        # push-off controller, which is its own project.
        self._emit("refused", f"{method} needs a real push-off, not a pose - the dog does it in "
                              f"sport mode, the twin cannot fake it")

    def stop(self, reason: str = "stop") -> None:
        """STOP. Drop everything queued and interrupt whatever is running, right now.

        This is the counterweight to auto-approved movement: if he mishears or misjudges, one
        word puts him back on his feet doing nothing. It never routes through the mind - a
        safety command that waits on a language model is not a safety command - and it leaves
        him standing where he is, holding his stance, until the next command arrives.
        """
        with self._lock:
            dropped = len(self._queue)
            self._queue.clear()
        if self._session is not None:
            self._session.abort.set()
        self._state.moving = False
        self._emit("stop", f"{reason}" + (f" (dropped {dropped} queued)" if dropped else ""))

    def wait(self, timeout: Optional[float] = None) -> bool:
        """Block until the queued motion finishes. Returns True if idle.

        Polls rather than blocking outright: if the session thread dies (the window was closed,
        or the physics threw) nothing will ever set `_idle`, and a caller that waited on the
        event alone would hang until its timeout. Found the hard way - a stray viewer.close()
        killed the worker and every /wait blocked for the full ten minutes."""
        deadline = (timeout if timeout is not None else 600.0)
        step = 0.1
        waited = 0.0
        while waited < deadline:
            if self._idle.wait(step):
                return True
            if self._thread is not None and not self._thread.is_alive():
                return True                       # nobody left to finish the job
            waited += step
        return self._idle.is_set()

    # -- the contract ----------------------------------------------------------
    def speak(self, text: str) -> None:
        self._state.last_speech = text
        detail = text
        if self.voice is not None:
            try:
                r = self.voice.render(text)
                detail = f"{text}   -> {r.path.name}"
            except Exception as e:
                detail = f"{text}   (voice failed: {e})"
        self._emit("speak", detail)

    def sound(self, name: str) -> None:
        if name not in SOUNDS:
            self._emit("refused", f"no such sound: {name}")
            return
        self._state.last_sound = name
        self._emit("sound", f"{name}.mp3")

    def posture(self, name: str) -> None:
        """Actually ASSUME the posture: ramp the joints to the pose and hold it.

        This used to set a label and emit an event without moving a single joint, so he would
        announce that he was sitting while standing there (Bill, 2026-08-23: "he didnt sit, even
        though he said he was"). The poses live in o2_gait.POSE and are measured, not asserted.
        """
        G, *_ = _sim()
        target = G.POSE.get(name)
        if target is None:
            if name == "damp":                    # limp: no pose to hold, just stop commanding
                self.stop("damped")
                self._state.posture = "damp"
                self._emit("posture", "damp (limp)")
                return
            self._emit("refused", f"no such posture: {name}")
            return
        self.start()
        self._idle.clear()
        with self._lock:
            self._queue.append(("pose", name, target, 2.5, True))

    def move(self, vx: float, vy: float, vyaw: float, duration: float) -> None:
        """Bounded blind motion — the registry's `walk`/`turn`, after approval."""
        gov = self._governor()
        ctl = FixedCmd(vx, vy, vyaw, duration, governor=gov)
        self._run_controller(ctl, duration + 1.0,
                             f"move vx={vx:+.2f} vy={vy:+.2f} vyaw={vyaw:+.2f} {duration:.1f}s")

    def look(self, yaw: float, pitch: float) -> None:
        # The Go2's head is fixed to the body; "look" is expressive, not a joint. Recorded so the
        # transcript matches StubBody's, and so a future pan/tilt (or a body yaw) can honour it.
        self._emit("look", f"yaw={yaw:+.0f}° pitch={pitch:+.0f}°")

    def state(self) -> BodyState:
        return self._state

    def park(self, reason: str) -> None:
        """Watchdog action. Stop commanding motion and settle — the twin's zero command is a stand."""
        with self._lock:
            self._queue.clear()               # drop anything not yet started
        self._state.moving = False
        self._state.posture = "sit"
        self._emit("park", reason)
        self.sound("unsure")

    # -- richer locomotion, still behind the same gates -------------------------
    def go_to(self, x: float, y: float, seconds: float = 40.0, avoid: bool = True) -> None:
        """Approach-and-park at a world point. `avoid` steers AROUND obstacles (rung 5) with the
        stop governor still underneath as the floor; without it he parks but merely stops dead at
        the first thing in the way (measured 2026-08-22 — a watched patrol ended 'STOPPED by
        obstacle' half way round, which is what motivated wiring the planner in here)."""
        G, ParkController, _, _, _, _, _, AvoidController, _, _ = _sim()
        clearance, gov = self._sensing()
        if avoid:
            ctl = AvoidController((float(x), float(y)), clearance, governor=gov)
        else:
            ctl = ParkController((float(x), float(y)), governor=gov)
        self._run_controller(ctl, seconds, f"go_to ({x:+.2f}, {y:+.2f})", marker=(x, y))

    def sleep(self) -> None:
        """Lie down and then go slack — what "go to sleep" should actually mean for a dog.

        He was answering it with "I am drifting off" and standing there wide awake. Damping from
        a fold is safe (he is already on the floor); damping from a stand would drop him.
        """
        G, *_ = _sim()
        self.start()
        self._idle.clear()
        with self._lock:
            self._queue.append(("pose", "lie", G.POSE["lie"], 2.5, True))
            self._queue.append(("damp", None, None, None, None))

    # -- movement primitives ---------------------------------------------------
    # Small, composable pieces. Most of what he could not do was not missing physics - it was a
    # missing NAME for a combination the gait already supports. Strafing was calibrated back in
    # rung 1 and simply never exposed; a lunge is a bounded burst; backing off is a negative vx
    # with the yaw held. Naming them is what lets the mind reach them, and lets bigger behaviours
    # (dodging, flanking, a deterrent display) be written as sequences instead of new controllers.
    def strafe(self, vy: float = 0.25, duration: float = 2.0) -> None:
        """Sideways, body still facing forward. + is left. 0.067-0.323 m/s, measured."""
        G, *_ = _sim()
        v = max(-G.LAT_MAX, min(G.LAT_MAX, float(vy)))
        self.move(0.0, v, 0.0, float(duration))

    def lunge(self, distance: float = 0.5) -> None:
        """A short hard burst forward, then stop dead. The deterrent move, and the basis of a
        pounce: it is not faster than his top speed, it just spends all of it at once."""
        G, *_ = _sim()
        speed = G.SPEED_MAX
        self.move(0.60, 0.0, 0.0, max(0.3, abs(float(distance)) / speed))

    def back_away(self, distance: float = 0.6) -> None:
        """Retreat WITHOUT turning round - eyes (and, later, camera) stay on whatever he is
        backing away from."""
        G, *_ = _sim()
        self.move(-0.45, 0.0, 0.0, max(0.4, abs(float(distance)) / G.BWD_MAX))

    def turn_by(self, degrees: float, rate: float = 0.40) -> None:
        """Turn a definite ANGLE, not a rate for a guessed time.

        "spin all the way around, full 360 degrees" produced `turn vyaw=3.60 duration=1.0` and
        moved him 25 degrees: 3.6 rad/s is seven times what the gait can do, so it clamped to the
        ceiling and ran for one second (Bill's transcript, 2026-08-23). Rate x time is the wrong
        primitive to hand a language model. This one takes the angle, converts a SAFE rate through
        the measured yaw calibration, and derives the duration - so 360 means 360.
        """
        G, *_ = _sim()
        rad = math.radians(float(degrees))
        rate = min(max(abs(float(rate)), G.YAW_MIN), G.YAW_MAX)
        if abs(rad) < 1e-3:
            return
        cmd, _note = G.calibrate_vyaw(rate if rad > 0 else -rate)
        seconds = abs(rad) / rate
        gov = self._governor()
        ctl = FixedCmd(0.0, 0.0, cmd, seconds, governor=gov)
        self._run_controller(ctl, seconds + 1.0, f"turn {degrees:+.0f} deg at {rate:.2f} rad/s")

    def follow(self, path=((2.0, 0.0), (2.0, 1.5)), speed: float = 0.25,
               seconds: float = 40.0) -> None:
        """Track and follow a leader (rung 2), governed.

        The registry's `follow` used to be `move(0.25, 0, 0)` for a few seconds - a blind forward
        shuffle that ignored the FollowController entirely. This runs the real thing: dynamic
        standoff, the measured 1.22 s response lag, and SAFE_MIN so his nose never reaches the
        leader. In the twin the leader is a scripted point; on the dog it becomes the UWB tag or
        the camera track, and nothing above this verb changes.
        """
        _, _, _, _, _, _, _, _, FollowController, Leader = _sim()
        gov = self._governor()
        # The leader must appear AHEAD OF HIM, not at a fixed world point. Leader's start defaults
        # to (1.2, 0) in world coordinates, so once he had walked anywhere "follow me" put the
        # leader behind him - or inside the crate - and the resulting fight between chasing it and
        # the obstacle governor is what drove 38-43 Nm against a 23.7 limit (measured from Bill's
        # session, 2026-08-23). Start and path are now placed in HIS frame: x forward, y left.
        x, y, yaw = self.pose
        c, sn = math.cos(yaw), math.sin(yaw)
        start = (x + 1.2 * c, y + 1.2 * sn)
        world_path = [(px * c - py * sn, px * sn + py * c) for px, py in path]
        leader = Leader(world_path, speed=float(speed), start=start)
        ctl = FollowController(leader, governor=gov)
        self._run_controller(ctl, seconds, f"follow leader at {speed:.2f} m/s",
                             marker=tuple(leader.pos))

    def patrol(self, route, loops: int = 1, seconds: float = 90.0, avoid: bool = True) -> None:
        """Walk a route (rung 3). Each leg is an avoidance controller by default, so a box beside
        the route is routed around rather than parked in front of."""
        G, _, _, PatrolController, _, _, _, AvoidController, _, _ = _sim()
        clearance, gov = self._sensing()
        pts = [tuple(p) for p in route]
        if avoid:
            ctl = PatrolController(pts, loops=loops, governor=gov,
                                   leg_factory=lambda tgt, g: AvoidController(tgt, clearance, governor=g))
            ctl.attach = lambda m, d: (clearance.attach(m, d), gov.attach(m, d))
        else:
            ctl = PatrolController(pts, loops=loops, governor=gov)
        self._run_controller(ctl, seconds, f"patrol {len(pts)}pt x{loops}", marker=pts[0])
