"""The body contract — one interface, many bodies.

Ø2-02 is the first body, not the only one: the BD-X inherits this same contract
(decision 2026-08-17, see notes/HANDOFF-2026-08-17.md). Nothing in this module knows
what a Go2 is.

SAFETY (README "the one rule"): this module contains **no transport to real hardware**.
StubBody is the only implementation that ships today. A real-robot body (speaking the
vendor transport) and a BD-X body arrive later behind these same verbs — and neither of them changes a line
above this one.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

# The R2 vocabulary actually present in assets/sounds/ (names normalised to underscores).
SOUNDS = (
    "proud", "shocked", "look", "determined", "excited", "very_excited", "unsure",
    "sad", "snappy", "laughter", "playful", "concerned", "chatter", "whistle",
    "scream", "whistling_excited", "whistle_inquisitive", "processing", "r2d2_scream",
)

POSTURES = ("stand", "sit", "lie", "down", "damp", "stretch")


@dataclass
class BodyEvent:
    """One thing the body did. The transcript of these IS the regression test."""
    t: float
    verb: str
    detail: str

    def __str__(self) -> str:
        return f"[{self.verb}] {self.detail}"


@dataclass
class BodyState:
    posture: str = "sit"
    moving: bool = False
    last_sound: Optional[str] = None
    last_speech: Optional[str] = None


class Body:
    """Five verbs and a state read. Every body implements exactly this."""

    name = "body"

    def speak(self, text: str) -> None: raise NotImplementedError
    def sound(self, name: str) -> None: raise NotImplementedError
    def posture(self, name: str) -> None: raise NotImplementedError
    def move(self, vx: float, vy: float, vyaw: float, duration: float) -> None: raise NotImplementedError
    def look(self, yaw: float, pitch: float) -> None: raise NotImplementedError
    def state(self) -> BodyState: raise NotImplementedError

    def park(self, reason: str) -> None:
        """Watchdog action: stop moving, sit, say so. Every body must be able to do this."""
        raise NotImplementedError


class StubBody(Body):
    """A dog made of print statements. Cannot be bricked, cannot burn a servo,
    cannot reach the network. This is where the behaviour gets proven."""

    name = "stub"

    def __init__(self, sink: Optional[Callable[[BodyEvent], None]] = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._state = BodyState()
        self._clock = clock
        self.events: List[BodyEvent] = []
        self._sink = sink

    # -- internals -------------------------------------------------------------
    def _emit(self, verb: str, detail: str) -> None:
        ev = BodyEvent(self._clock(), verb, detail)
        self.events.append(ev)
        if self._sink:
            self._sink(ev)

    # -- the contract ----------------------------------------------------------
    def speak(self, text: str) -> None:
        self._state.last_speech = text
        self._emit("speak", text)

    def sound(self, name: str) -> None:
        if name not in SOUNDS:
            self._emit("refused", f"no such sound: {name}")
            return
        self._state.last_sound = name
        self._emit("sound", f"{name}.mp3")

    def posture(self, name: str) -> None:
        if name not in POSTURES:
            self._emit("refused", f"no such posture: {name}")
            return
        self._state.posture = name
        self._state.moving = False
        self._emit("posture", name)

    def move(self, vx: float, vy: float, vyaw: float, duration: float) -> None:
        self._state.posture = "stand"
        self._state.moving = True
        self._emit("move", f"vx={vx:+.2f} vy={vy:+.2f} vyaw={vyaw:+.2f} for {duration:.1f}s")
        self._state.moving = False

    def look(self, yaw: float, pitch: float) -> None:
        self._emit("look", f"yaw={yaw:+.0f}° pitch={pitch:+.0f}°")

    def state(self) -> BodyState:
        return self._state

    def park(self, reason: str) -> None:
        self._state.moving = False
        self._state.posture = "sit"
        self._emit("park", reason)
        self.sound("unsure")
