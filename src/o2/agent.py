"""The agent — intent in, body out, with the gates and the watchdog in between.

This is the piece that moves to the dog unchanged. It knows about a Body (any body),
a Mind (any mind, at any URL), a registry, and a watchdog. It does not know what a Go2 is
and it has no network transport of its own.
"""
from __future__ import annotations

import inspect
import itertools
import re
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

from .body import Body
from .mind import PERSONA_SLIP, Mind, MindUnreachable, Thought
from .registry import MIND_MAY_SELF_INVOKE, Command, build_registry, resolve

WATCHDOG_TIMEOUT = 3.0  # seconds; decision 2026-08-17

# ---------------------------------------------------------------------------- vague instructions
# Bill's rule (2026-08-23): an instruction FROM HIM is its own authorisation, but "go away"
# should get a question, not a sprint. The mind was asked to make that call and could not: told
# to use [o2:ask=...] for vague orders, with the rule spelled out and then with worked examples,
# a 12B model still answered [o2:do=...] for 'go away', 'over there', 'do something', 'get out of
# the way' and 'go for a wander' - 0/5 both times, while scoring 5/5 on clear orders. So the test
# is made deterministic here, for the same reason STOP never goes through the model.
#
# The test is not "does it sound vague" but "did HE supply the numbers": a direction, a distance,
# a duration, a place I know, or himself. If a word like 'away' or 'there' appears and nothing
# anchors it, the target would have to be invented, and an invented target gates.
VAGUE_TOKENS = ("away", "there", "somewhere", "some where", "around", "something", "anything",
                "wander", "roam", "explore", "elsewhere", "off you go", "out of the way",
                "out of my way", "for a bit", "a while")
ANCHOR_TOKENS = ("forward", "forwards", "ahead", "straight", "back", "backward", "backwards",
                 "left", "right", "here", "me", "crate", "box", "wall", "gap", "corner",
                 "home", "origin", "start", "beginning", "spot", "north", "south", "east", "west",
                 "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten",
                 "metre", "meter", "metres", "meters", "second", "seconds", "step", "steps")


def instruction_is_specific(text: str) -> bool:
    """True when the operator's own words pin the target down, so his order authorises itself."""
    t = f" {(text or '').lower()} "
    if any(ch.isdigit() for ch in t):
        return True
    anchored = any(f" {a}" in t for a in ANCHOR_TOKENS)
    vague = any(v in t for v in VAGUE_TOKENS)
    if vague and not anchored:
        return False
    return anchored or not vague


# NAMING A PLACE IS DETERMINISTIC. The mind will not do it: told three separate ways - listed in
# the framing, spelled out in the reminder, and finally told outright that its place-memory lives
# in the BODY and that saying so does nothing - it still answers "I have noted the coordinates" and
# emits no directive (2026-08-23, places.json empty every time). It reads "remember" as a thought,
# not an act, and no wording has shifted that. Same call as STOP and the vague/clear test: decide
# it here, where a model cannot talk its way out of it.
PLACE_NAMING = re.compile(
    r"(?:remember|mark|save|tag|call|name)\s+(?:this|here|it)[^.,;]*?"
    r"(?:as|the)?\s*([A-Za-z][\w\- ]{0,23}?)\s*$", re.I)
# "as" and "the" survive the capture ("remember this spot as home" -> "as home"), which would
# store a place nobody can ask for by name. Strip the joining words too.
STOPWORDS = {"spot", "place", "location", "point", "position", "here", "this", "it", "one",
             "as", "the", "my", "our", "a", "an"}


def place_name(text):
    """The name he is assigning to where the dog is standing, or None."""
    m = PLACE_NAMING.search((text or "").strip().rstrip(".!?"))
    if not m:
        return None
    words = [w for w in m.group(1).strip().lower().split() if w not in STOPWORDS]
    return " ".join(words) or None


# REFUSING IS NOT AN ACTION. Measured 2026-08-23: told plainly in the framing and again in the
# reminder, he STILL emits a stray directive alongside an honest refusal - "I cannot jump. It is a
# physics impossibility for a machine of my construction" arriving with a posture change attached,
# ten times in one 48-line probe. The words are right and the body still twitches, which reads to
# the operator as a dog that refuses and then does something anyway.
#
# So it is decided here, like STOP and the vague/clear test before it: if the sentence is a
# refusal, the directive is dropped.
REFUSAL = re.compile(
    r"\bI (?:can ?not|cannot|can't|won't|will not|am unable to|do not|don't)\b"
    r"|\bI (?:lack|have no)\b"
    r"|\bnot (?:capable|able|possible|designed|built|equipped)\b"
    r"|\b(?:impossible|beyond my|outside my)\b", re.I)


def is_refusal(text):
    """True when the FIRST sentence declines the request.

    Two hard-won narrowings, both from measurement (2026-08-23):

    1. WORD BOUNDARIES. Without them "I have no" matched inside "I have NOted the location" -
       so 'remember this spot as home' had its directive silently dropped and the dog just
       stood there. A missing \b is exactly the kind of fault that would first show itself
       on the real dog, as a command that vanishes.
    2. FIRST SENTENCE ONLY. He is written to be sarcastic and self-deprecating, so "I do not"
       turns up rhetorically in asides all the time ("I do not seek to annihilate; I simply
       exist"). Every genuine refusal in the 48-line probe LEADS with it - "I cannot climb.
       Since I have no hands..." - so only the opening sentence is allowed to veto the body.
    """
    first = re.split(r"(?<=[.!?])\s", (text or "").strip(), maxsplit=1)[0]
    return bool(REFUSAL.search(first))


class Watchdog:
    """No word from the mind for `timeout` while the body is committed to motion → park.

    Lose Wi-Fi and the dog parks itself and beeps. This class is the whole reason the
    "mind lives on a server" plan is safe, so it is a real object with a real clock and
    it gets tested directly (see selftest.py), not a comment in a design doc.
    """

    def __init__(self, timeout: float = WATCHDOG_TIMEOUT,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.timeout = timeout
        self._clock = clock
        self._last_contact = clock()
        self.tripped = False

    def heartbeat(self) -> None:
        self._last_contact = self._clock()
        self.tripped = False

    def elapsed(self) -> float:
        return self._clock() - self._last_contact

    def check(self, body: Body, *, committed: bool) -> bool:
        """Returns True if it tripped this call. `committed` = the body is relying on the mind."""
        if not committed or self.tripped:
            return False
        if self.elapsed() >= self.timeout:
            self.tripped = True
            body.park(f"mind silent {self.elapsed():.1f}s (watchdog {self.timeout:.0f}s)")
            return True
        return False


def call_command(cmd, kwargs):
    """Run a command with arguments that came from a LANGUAGE MODEL - i.e. untrusted input.

    Bill asked for "patrol the ball at 3 meter distance"; the mind sent `patrol distance=3`,
    the TypeError went straight up through converse(), and the whole console died mid-sentence
    (2026-08-23). Anything the mind can name, it can misname. So: keep only the parameters the
    command actually accepts, and treat a failure inside the command as a refusal rather than
    as the end of the session. Returns (ok, note).
    """
    fn = cmd.run
    if fn is None:
        return False, "command has nothing to run"
    kept, dropped = dict(kwargs), []
    try:
        params = inspect.signature(fn).parameters
        if not any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values()):
            kept = {k: v for k, v in kwargs.items() if k in params}
            dropped = [k for k in kwargs if k not in params]
    except (TypeError, ValueError):
        pass                                     # unintrospectable: try it as given
    try:
        fn(**kept)
    except Exception as e:                       # noqa: BLE001 - a bad argument is not fatal
        return False, f"{type(e).__name__}: {e}"
    return True, ("ignored " + ", ".join(dropped)) if dropped else ""


@dataclass
class Result:
    status: str                      # executed | awaiting_approval | refused | no_such_command
    command: Optional[str] = None
    detail: str = ""
    request_id: Optional[str] = None
    risk: Optional[str] = None
    gate: Optional[str] = None


@dataclass
class Pending:
    request_id: str
    command: Command
    kwargs: Dict[str, Any] = field(default_factory=dict)


class Agent:
    def __init__(self, body: Body, mind: Mind, *, fallback: Optional[Mind] = None,
                 watchdog: Optional[Watchdog] = None, auto_execute: bool = False) -> None:
        # auto_execute: does an [o2:do=...] — the mind acting on an explicit instruction it is
        # confident about — run immediately, or still wait for a typed approval? The operator
        # telling him to move IS the authorisation (Bill, 2026-08-23), so the twin sets this.
        # A body that can reach real hardware leaves it False and everything gates.
        self.auto_execute = auto_execute
        self.body = body
        self.mind = mind
        self.fallback = fallback
        self.registry = build_registry(body)
        self.watchdog = watchdog or Watchdog()
        self.pending: Dict[str, Pending] = {}
        self._ids = itertools.count(1)
        self.log: List[Result] = []
        self.last_failure = None
        self.drifted = False

    # -- command execution -----------------------------------------------------
    def execute(self, name: str, /, *, requester: str = "operator", **kwargs: Any) -> Result:
        # `name` is positional-only: a command may itself take a kwarg called "name"
        # (sound does), and without the / that collides. Found by selftest.py.
        cmd = self.registry.get(name)
        if cmd is None:                      # vocabulary drift: accept the obvious synonyms
            name, kwargs = resolve(name, kwargs)
            cmd = self.registry.get(name)
        if cmd is None:
            return self._record(Result("no_such_command", name, "not in the registry"))

        if cmd.gate == "forbidden":
            return self._record(Result("refused", name, cmd.description,
                                       risk=cmd.risk, gate=cmd.gate))

        # The mind may only ACT on expression. For anything else it may only ASK: an
        # approval-gated command from the mind becomes a pending request and waits for the
        # operator, exactly as if the operator had typed it. The doctrine is "the mind cannot
        # MOVE the body", not "the mind cannot speak a request" - and making it ask in
        # structured form is what lets Bill say "go to the crate" in plain English instead of
        # hand-translating it into /cmd. Nothing here can execute; only `approve` executes.
        if requester == "mind" and name not in MIND_MAY_SELF_INVOKE and cmd.gate != "approval":
            return self._record(Result("refused", name,
                                       "the mind may not self-invoke this; it must ask",
                                       risk=cmd.risk, gate=cmd.gate))

        if cmd.gate == "approval":
            rid = f"req-{next(self._ids):03d}"
            self.pending[rid] = Pending(rid, cmd, kwargs)
            return self._record(Result("awaiting_approval", name,
                                       "needs a biometric-confirmed operator approval "
                                       "(here: `approve %s`)" % rid,
                                       request_id=rid, risk=cmd.risk, gate=cmd.gate))

        ok, note = call_command(cmd, kwargs)     # direct / low
        if not ok:
            return self._record(Result("refused", name, note, risk=cmd.risk, gate=cmd.gate))
        return self._record(Result("executed", name, "direct" + (f" ({note})" if note else ""),
                                   risk=cmd.risk, gate=cmd.gate))

    def approve(self, request_id: str) -> Result:
        p = self.pending.pop(request_id, None)
        if p is None:
            return self._record(Result("no_such_command", None, f"no pending request {request_id}"))
        ok, note = call_command(p.command, p.kwargs)
        if not ok:
            return self._record(Result("refused", p.command.name, note, request_id=request_id,
                                       risk=p.command.risk, gate=p.command.gate))
        return self._record(Result("executed", p.command.name, f"approved ({request_id})",
                                   request_id=request_id, risk=p.command.risk, gate=p.command.gate))

    def deny(self, request_id: str) -> Result:
        p = self.pending.pop(request_id, None)
        if p is None:
            return self._record(Result("no_such_command", None, f"no pending request {request_id}"))
        return self._record(Result("refused", p.command.name, f"denied by operator ({request_id})",
                                   request_id=request_id, risk=p.command.risk, gate=p.command.gate))

    def _record(self, r: Result) -> Result:
        self.log.append(r)
        return r

    # -- conversation ----------------------------------------------------------
    def converse(self, utterance: str) -> Thought:
        """Ask the mind, then let the body carry the answer. A silent mind parks the body."""
        self.body.sound("processing")          # the beep that hides the round trip
        try:
            sensed = ""
            sense_line = getattr(self.body, "sense_line", None)
            if callable(sense_line):
                try:
                    sensed = sense_line()
                except Exception:      # noqa: BLE001 - senses must never break a conversation
                    sensed = ""
            thought = self.mind.think(utterance, context=sensed)
            self.watchdog.heartbeat()
        except MindUnreachable as e:
            # The watchdog governs MOTION, not conversation. A dog standing still while his
            # mind thinks is fine - that is what the processing beep is for. A dog *walking*
            # when the link drops must stop. Found 2026-08-21 by running it: a slow first turn
            # sat him down mid-sentence, which is not what "watchdog" was ever supposed to mean.
            moving = self.body.state().moving
            self.watchdog.check(self.body, committed=moving)
            if moving and not self.watchdog.tripped:
                self.body.park(f"mind unreachable while moving: {e}")
            if self.fallback is None:
                raise
            thought = self.fallback.think(utterance)
            thought.source = "fallback"

        self.last_failure = None
        specific = instruction_is_specific(utterance)
        # A refusal that still moves the body is worse than either half alone.
        refusing = is_refusal(thought.text)
        for name, arg in thought.directives:
            if refusing and name in ("do", "ask", "request", "move"):
                self.last_failure = (arg.split()[0] if arg else "?", "suppressed",
                                     "he said he could not, so the directive was dropped")
                continue
            self._apply_directive(name, arg, specific=specific)

        # DRIFT WATCH. He is OMEGA-ARC-brained, so the brief is NOT restated every turn - that
        # would trample the runtime's own memory and voice (Bill, 2026-08-23). Instead notice when
        # he has strayed and carry the reminder on the NEXT turn only. This lives in the agent, not
        # the console, so every caller benefits - the console, the probe, and whatever drives the
        # real dog later.
        # He was told to name a place. Do it, whatever the mind did or did not emit.
        # UNCONDITIONALLY. This used to stand down whenever the mind had emitted any directive
        # mentioning "remember", on the assumption that the mind's own directive would do the job.
        # It frequently does not - the name can be wrong or missing, the verb can be one the
        # registry has never heard of, or the directive can be dropped by the refusal guard - and
        # in every one of those cases NOTHING was stored while the code claimed to be
        # deterministic. That is how 'remember this spot as home' passed one probe run and failed
        # the next (2026-08-23). A path is either decided here or it is not.
        #
        # Safe to double up: remember() just writes the name to the current pose, ours runs AFTER
        # the mind's directives, and ours takes its name from the operator's own words.
        named = place_name(utterance)
        if named and self.registry.get("remember") is not None:
            self.execute("remember", requester="operator", name=named)

        self.drifted = bool(PERSONA_SLIP.search(thought.text or "")) or bool(self.last_failure)
        if self.drifted:
            setattr(self.mind, "remind_next", True)
        if thought.text:
            self.body.speak(thought.text)
        return thought

    def _apply_directive(self, name: str, arg: str, specific: bool = True) -> None:
        if name == "sound":
            self.execute("sound", requester="mind", name=arg or "chatter")
        elif name == "look":
            try:
                self.execute("look", requester="mind", yaw=float(arg or 0.0), pitch=0.0)
            except ValueError:
                pass
        elif name in ("do", "ask", "request", "move"):
            # Movement the mind is proposing. WHICH directive it chose is the whole point:
            #   do   -> the operator told him to, and he is sure what was meant. His instruction
            #           is the authorisation, so it runs (when auto_execute is on).
            #   ask  -> his own idea, or a guess at a vague instruction. It gates, every time,
            #           even on the twin: "go away" should get a question, not a sprint.
            parts = (arg or "").split()
            if not parts:
                return
            kwargs = {}
            for tok in parts[1:]:
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    kwargs[k] = v
            r = self.execute(parts[0], requester="mind", **kwargs)
            # A directive that resolves to nothing used to vanish silently, which is exactly what
            # "he said it but did not do it" looked like from the console. Keep it where it can
            # be shown, so vocabulary drift is visible instead of just quietly ineffective.
            if r.status in ("no_such_command", "refused"):
                self.last_failure = (parts[0], r.status, r.detail)
            # He may only claim confidence about an instruction that WAS specific. If he says
            # "do" about a vague one, that is exactly the invented target Bill warned about, and
            # it is downgraded to a question rather than trusted.
            confident = name in ("do", "move") and specific
            if confident and self.auto_execute and r.status == "awaiting_approval":
                r = self.approve(r.request_id)
            self.last_request = r
        else:
            self.execute(name, requester="mind")
