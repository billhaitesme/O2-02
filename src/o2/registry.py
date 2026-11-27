"""Ø2-02's command registry — the authority for what the body may be asked to do, and how.

Deliberately mirrors OMEGA-ARC's own IX-D registry vocabulary (`risk` / `gate` / `surfaces`,
ADR 0015) so these entries can be lifted into `backend/services/command_registry.py`
without translation when the embodiment slice ships.

  direct     — low risk, expressive; executes immediately, recorded.
  approval   — locomotion; becomes a bounded request that executes ONLY after an
               operator approval (biometric, on the mobile console, in the real system).
  forbidden  — never executes; the attempt is refused and recorded.

The gate policy encodes the safety doctrine (README): the mind gets expressive control
for free, and never gets locomotion for free. Commands earn promotion from `approval`
to `direct` with recorded evidence — autonomy as a ladder, not an assumption.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional

RISK_LEVELS = ("low", "medium", "high", "forbidden")
GATES = ("direct", "approval", "forbidden")


@dataclass(frozen=True)
class Command:
    name: str
    title: str
    description: str
    risk: str
    gate: str
    run: Optional[Callable[..., None]] = None
    surfaces: tuple = ("console", "mobile", "desktop")

    def __post_init__(self) -> None:
        assert self.risk in RISK_LEVELS, f"bad risk: {self.risk}"
        assert self.gate in GATES, f"bad gate: {self.gate}"
        if self.gate == "direct":
            assert self.risk == "low", "only low-risk commands may execute directly"


def _patrol_fn(body):
    """Patrol a real ROUTE when the body can (TwinBody), else the stub's bounded forward walk.

    The five Body verbs are the floor, not the ceiling: a body that also knows how to navigate
    should be asked to navigate. Capability is detected, never assumed, so StubBody — which has
    only the five — keeps working unchanged, and so does any future real-dog body.
    """
    if callable(getattr(body, "patrol", None)):
        def run(route=((2.0, 0.0), (0.0, 0.0)), loops=1, duration=90.0):
            body.patrol([tuple(p) for p in route], loops=int(loops), seconds=float(duration))
        return run
    return lambda duration=30.0: body.move(0.3, 0.0, 0.0, float(duration))


def _follow_fn(body):
    """The real follow controller when the body has one; the stub's forward shuffle otherwise."""
    if callable(getattr(body, "follow", None)):
        def run(speed=0.25, duration=40.0, path=((2.0, 0.0), (2.0, 1.5))):
            body.follow([tuple(p) for p in path], speed=float(speed), seconds=float(duration))
        return run
    return lambda duration=5.0: body.move(0.25, 0.0, 0.0, float(duration))


def _goto_fn(body):
    """go_to exists only for bodies that can navigate; None means 'do not register it'."""
    if callable(getattr(body, "go_to", None)):
        def run(x=1.0, y=0.0, duration=40.0):
            body.go_to(float(x), float(y), seconds=float(duration))
        return run
    return None


# ---------------------------------------------------------------------------- sport mode
# Unitree's own controller already does almost everything on Bill's wishlist, tuned, on the real
# hardware: WalkUpright literally rears onto the hind legs and walks; FrontPounce is the lunge;
# FreeBound is the bounding gait he asked about; RecoveryStand rights him after a fall. Building
# any of that from scratch in MuJoCo would be weeks spent reproducing a closed-source controller
# that ships with the dog - and the twin's basic trot cannot do it anyway.
#
# So they are registered NOW, with their gates, and the BODY decides whether it can perform them.
# TwinBody refuses honestly ("the real dog does this in sport mode"); the real-dog body, when it
# exists, will call the vendor's sport client - which lives OUTSIDE this package, because Track A
# ships no transport to the dog and a selftest enforces that by scanning these files. (It caught
# this very comment naming the vendor SDK, which is the check working.) Same capability detection
# as patrol/follow/go_to: the vocabulary, risk levels and gates are settled before hardware.
#
# (name, SportClient method, risk, one-liner)
SPORT_MOVES = (
    ("pounce",    "FrontPounce",    "high",   "Spring forward at whatever is in front of you."),
    ("jump",      "FrontJump",      "high",   "Jump forward."),
    ("upright",   "WalkUpright",    "high",   "Rear onto the hind legs and walk like that."),
    ("handstand", "HandStand",      "high",   "Up onto the front legs."),
    ("bound",     "FreeBound",      "high",   "The bounding gait - his fastest."),
    ("front_flip","FrontFlip",      "high",   "A forward somersault. Hard on the machine."),
    ("back_flip", "BackFlip",       "high",   "A backward somersault. Hard on the machine."),
    ("trot_run",  "TrotRun",        "medium", "A running trot - faster than the normal walk."),
    ("recover",   "RecoveryStand",  "medium", "Get back on his feet after falling."),
    ("scrape",    "Scrape",         "medium", "Paw at the ground with a front leg."),
    ("dance",     "Dance1",         "medium", "A dance."),
    ("hello",     "Hello",          "medium", "Wave a front leg."),
    ("heart",     "Heart",          "medium", "The heart gesture."),
    ("body_pose", "Euler",          "medium", "Tilt the body without stepping (roll/pitch/yaw)."),
)


def _sport_fn(body, method):
    """Perform it if the body can; otherwise say plainly which body could."""
    def run(**kwargs):
        fn = getattr(body, "sport", None)
        if callable(fn):
            return fn(method, **kwargs)
        raise RuntimeError(f"{method} is a sport-mode move; this body cannot perform it")
    return run


def build_registry(body) -> Dict[str, Command]:
    """The registry is built against a Body — any body."""
    c: List[Command] = [
        # ---- direct / low: expression. Free, because nothing can be hurt by it. ----
        Command("speak", "Speak", "Say a line in Ø2-02's voice.", "low", "direct",
                lambda text="": body.speak(text)),
        Command("sound", "Play R2 sound", "Play one clip from the R2-D2 vocabulary.", "low", "direct",
                lambda name="chatter": body.sound(name)),
        Command("look", "Look", "Point the head. No translation of the body.", "low", "direct",
                lambda yaw=0.0, pitch=0.0: body.look(float(yaw), float(pitch))),
        Command("sit", "Sit", "Settle to the ground in place.", "low", "direct",
                lambda: body.posture("sit")),
        Command("stand", "Stand", "Stand in place. No translation.", "low", "direct",
                lambda: body.posture("stand")),
        Command("stretch", "Stretch", "A play bow, in place.", "low", "direct",
                lambda: body.posture("stretch")),
        Command("lie", "Lie down", "Settle belly-down in place.", "low", "direct",
                lambda: body.posture("lie")),
        Command("down", "Down", "Lie down (what you actually say to a dog).", "low", "direct",
                lambda: body.posture("lie")),
        Command("damp", "Go limp", "Stop holding any pose - motors slack.", "low", "direct",
                lambda: body.posture("damp")),
        Command("crouch", "Crouch", "Low and wide, still on all four feet.", "low", "direct",
                lambda: body.posture("crouch")),
        Command("tall", "Stand tall", "Every joint extended - the big stance.", "low", "direct",
                lambda: body.posture("tall")),
        Command("remember", "Remember this place", "Tag where he is standing with a name.",
                "low", "direct",
                (lambda name="here": body.remember(name))
                if callable(getattr(body, "remember", None)) else (lambda name="here": None)),
        Command("sleep", "Sleep", "Lie down and go slack.", "low", "direct",
                (lambda: body.sleep()) if callable(getattr(body, "sleep", None))
                else (lambda: body.posture("damp"))),

        # ---- approval / medium: locomotion. He leaves the spot he is standing on. ----
        Command("walk", "Walk", "Translate at a bounded velocity for a bounded time.", "medium", "approval",
                lambda vx=0.3, vy=0.0, vyaw=0.0, duration=1.0:
                    body.move(float(vx), float(vy), float(vyaw), float(duration))),
        Command("turn", "Turn", "Rotate in place at a bounded rate.", "medium", "approval",
                lambda vyaw=0.5, duration=1.0: body.move(0.0, 0.0, float(vyaw), float(duration))),
        Command("follow", "Follow", "Track and follow the operator.", "medium", "approval",
                _follow_fn(body)),
        Command("strafe", "Strafe", "Step sideways without turning (+ is left).",
                "medium", "approval",
                (lambda vy=0.25, duration=2.0: body.strafe(float(vy), float(duration)))
                if callable(getattr(body, "strafe", None)) else
                (lambda vy=0.25, duration=2.0: body.move(0.0, float(vy), 0.0, float(duration)))),
        Command("lunge", "Lunge", "A short hard burst forward, then stop dead.",
                "medium", "approval",
                (lambda distance=0.5: body.lunge(float(distance)))
                if callable(getattr(body, "lunge", None)) else
                (lambda distance=0.5: body.move(0.5, 0.0, 0.0, 1.0))),
        Command("back_away", "Back away", "Retreat without turning round.", "medium", "approval",
                (lambda distance=0.6: body.back_away(float(distance)))
                if callable(getattr(body, "back_away", None)) else
                (lambda distance=0.6: body.move(-0.3, 0.0, 0.0, 2.0))),
        Command("face", "Face a point", "Turn on the spot to point at somewhere.",
                "medium", "approval",
                (lambda x=1.0, y=0.0: body.face(float(x), float(y)))
                if callable(getattr(body, "face", None)) else (lambda x=1.0, y=0.0: None)),
        Command("rear_strike", "Rear and strike",
                "Rear onto the hind legs and flail the front ones.", "high", "approval",
                (lambda beats=3, push=2.0: body.rear_strike(int(beats), float(push)))
                if callable(getattr(body, "rear_strike", None)) else (lambda **kw: None)),
        Command("body_block", "Body block",
                "Put himself between a threat and someone, facing the threat.",
                "high", "approval",
                (lambda threat_x=2.0, threat_y=0.0, protect_x=0.0, protect_y=0.0, standoff=0.8:
                    body.body_block((float(threat_x), float(threat_y)),
                                    (float(protect_x), float(protect_y)), float(standoff)))
                if callable(getattr(body, "body_block", None)) else
                (lambda **kw: None)),
        Command("go_to_place", "Go to a named place", "Walk to somewhere he was told the name of.",
                "medium", "approval",
                (lambda name="home", duration=60.0: body.go_to_place(name, float(duration)))
                if callable(getattr(body, "go_to_place", None)) else
                (lambda name="home", duration=60.0: None)),
        Command("turn_by", "Turn by an angle", "Turn a definite number of degrees (+ is left).",
                "medium", "approval",
                (lambda degrees=90.0, rate=0.40: body.turn_by(float(degrees), float(rate)))
                if callable(getattr(body, "turn_by", None)) else
                (lambda degrees=90.0, rate=0.40: body.move(0.0, 0.0, 0.5, abs(float(degrees)) / 30.0))),
        Command("patrol", "Patrol", "Walk a route unattended.", "high", "approval",
                _patrol_fn(body)),

        # ---- forbidden: the doctrine, in executable form. ----
        Command("flash_firmware", "Flash firmware",
                "REFUSED. Nothing in this project ever flashes anything to the dog (README, the one rule).",
                "forbidden", "forbidden"),
        Command("factory_reset", "Factory reset",
                "REFUSED. Would wipe the configuration this stack depends on.", "forbidden", "forbidden"),
        Command("firmware_update", "Accept firmware update",
                "REFUSED. An unattended update can change the interfaces this stack depends on.",
                "forbidden", "forbidden"),
        Command("set_model", "Change conversational model",
                "REFUSED. Model Lock is an operator action on the console (ADR-IX-001).",
                "forbidden", "forbidden"),
    ]
    # Sport mode: Unitree's own moves. Registered whatever the body is, so the gates and the
    # vocabulary exist before the hardware does; the body decides if it can actually do them.
    for name, method, risk, doc in SPORT_MOVES:
        c.append(Command(name, name.replace("_", " ").title(), doc, risk, "approval",
                         _sport_fn(body, method)))

    # Navigation, only for a body that can navigate. Same gate as any other locomotion: he
    # leaves the spot he is standing on, so the operator authorises it.
    goto = _goto_fn(body)
    if goto is not None:
        c.append(Command("go_to", "Go to", "Walk to a point in the world frame, routing around "
                         "obstacles.", "medium", "approval", goto))
    return {cmd.name: cmd for cmd in c}


# ---------------------------------------------------------------------------- vocabulary drift
# Over a long conversation the mind keeps issuing directives but stops using the EXACT command
# names, inventing plausible ones instead: measured 2026-08-23 in one 16-turn conversation, it
# sent `move_to target=crate` (turn 9), `spin` (11), `lie_down` (12) and `turn_left` (15). Every
# one hit no_such_command and did nothing, which is precisely what "he says it but does not do
# it" looked like from the console. Arguing with a model about spelling is a losing game, so the
# synonyms are simply accepted. Anything with an obvious canonical form belongs here.
ALIASES = {
    "move_to": ("go_to", {}), "moveto": ("go_to", {}), "walk_to": ("go_to", {}),
    "goto": ("go_to", {}), "go_to_point": ("go_to", {}), "navigate": ("go_to", {}),
    "come": ("go_to", {}), "come_here": ("go_to", {}), "approach": ("go_to", {}),
    "spin": ("turn_by", {"degrees": 360}), "spin_around": ("turn_by", {"degrees": 360}),
    "turn_around": ("turn_by", {"degrees": 180}), "rotate": ("turn_by", {}),
    "turn_left": ("turn_by", {"degrees": 90}), "turn_right": ("turn_by", {"degrees": -90}),
    "left": ("turn_by", {"degrees": 90}), "right": ("turn_by", {"degrees": -90}),
    "turn_by_degrees": ("turn_by", {}), "turnby": ("turn_by", {}),
    "lie_down": ("lie", {}), "liedown": ("lie", {}), "lay": ("lie", {}), "lay_down": ("lie", {}),
    "sit_down": ("sit", {}), "sitdown": ("sit", {}),
    "stand_up": ("stand", {}), "standup": ("stand", {}), "get_up": ("stand", {}),
    "walk_forward": ("walk", {}), "forward": ("walk", {}), "move_forward": ("walk", {}),
    "walk_backward": ("walk", {"vx": -0.3}), "back_up": ("walk", {"vx": -0.3}),
    "backward": ("walk", {"vx": -0.3}), "reverse": ("walk", {"vx": -0.3}),
    "follow_me": ("follow", {}), "track": ("follow", {}),
    "go_to_sleep": ("sleep", {}), "rest": ("sleep", {}), "nap": ("sleep", {}),
    "play_sound": ("sound", {}), "make_sound": ("sound", {}), "speak_text": ("speak", {}),
    # the defensive moves, which he narrates under half a dozen names
    "strike": ("rear_strike", {}), "rear": ("rear_strike", {}), "rear_up": ("rear_strike", {}),
    "flail": ("rear_strike", {}), "attack": ("rear_strike", {}), "defend": ("rear_strike", {}),
    "block": ("body_block", {}), "interpose": ("body_block", {}),
    "get_between": ("body_block", {}), "shield": ("body_block", {}), "guard": ("body_block", {}),
    "pounce_at": ("lunge", {}), "charge": ("lunge", {}),
    "sidestep": ("strafe", {}), "step_aside": ("strafe", {}), "strafe_left": ("strafe", {}),
    "strafe_right": ("strafe", {"vy": -0.25}),
    "retreat": ("back_away", {}), "back_off": ("back_away", {}),
    "mark": ("remember", {}), "tag": ("remember", {}), "save_place": ("remember", {}),
    "go_home": ("go_to_place", {"name": "home"}), "return_home": ("go_to_place", {"name": "home"}),
    "goto_place": ("go_to_place", {}), "go_to_named": ("go_to_place", {}),
    "head_tilt": ("look", {}), "tilt_head": ("look", {}), "look_at": ("look", {}),
}


def resolve(name, kwargs):
    """Map a drifted command name onto the real one. Returns (name, kwargs)."""
    hit = ALIASES.get((name or "").strip().lower())
    if hit is None:
        return name, kwargs
    canon, extra = hit
    merged = dict(extra)
    merged.update(kwargs)            # anything he actually specified wins over the alias default
    return canon, merged


# Which commands the MIND may invoke on its own initiative, unprompted, with no gate.
# Expression only — never locomotion. This is the safety doctrine as a data structure.
# Expression, plus the POSTURES. A posture does not translate the body - he stays on the spot
# he is standing on - so it is the same risk class as a sound or a head turn, and "sit" ought to
# work when Bill says "sit". Locomotion is what stays gated. (2026-08-23: postures were not in
# here, so asking him to sit produced a dog who SAID he was sitting and did not move.)
MIND_MAY_SELF_INVOKE = frozenset({"speak", "sound", "look",
                                  "sit", "stand", "lie", "down", "stretch", "damp", "sleep",
                                  "crouch", "tall", "remember"})
