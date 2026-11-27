"""Behaviour regression suite - no human, no microphone, no dog.

This is the point of Track A: the rules that keep the real dog safe are asserted here,
where breaking them costs nothing. Run it before any change ships toward hardware.

    python -m o2 --selftest
"""
from __future__ import annotations

import re
from pathlib import Path
from typing import Callable, List, Tuple

from .agent import Agent, Watchdog
from .body import StubBody
from .mind import LocalMind, Mind, MindUnreachable, parse_directives
from .registry import build_registry

RESULTS: List[Tuple[str, bool, str]] = []


def check(name: str) -> Callable:
    def deco(fn):
        try:
            fn()
            RESULTS.append((name, True, ""))
        except AssertionError as e:
            RESULTS.append((name, False, str(e) or "assertion failed"))
        except Exception as e:
            RESULTS.append((name, False, f"{type(e).__name__}: {e}"))
        return fn
    return deco


class _Dead(Mind):
    def describe(self):
        return "(dead)"

    def think(self, utterance, context=""):
        raise MindUnreachable("test: mind down")


class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def _agent(mind=None, watchdog=None):
    body = StubBody()
    return body, Agent(body, mind or LocalMind(), fallback=LocalMind(), watchdog=watchdog)


# --------------------------------------------------------------------------- gates
@check("direct/low commands execute immediately")
def _():
    body, a = _agent()
    r = a.execute("sit")
    assert r.status == "executed", r
    assert body.state().posture == "sit", body.state()


@check("locomotion does NOT move the body without approval")
def _():
    body, a = _agent()
    r = a.execute("walk", vx=0.3, duration=2)
    assert r.status == "awaiting_approval", r
    assert not any(e.verb == "move" for e in body.events), "the body MOVED before approval"


@check("approval releases the held command, once")
def _():
    body, a = _agent()
    rid = a.execute("walk", vx=0.3, duration=2).request_id
    assert a.approve(rid).status == "executed"
    assert any(e.verb == "move" for e in body.events), "approved walk did not move"
    assert a.approve(rid).status == "no_such_command", "an approval was replayable"


@check("denial discards the held command")
def _():
    body, a = _agent()
    rid = a.execute("turn").request_id
    assert a.deny(rid).status == "refused"
    assert not any(e.verb == "move" for e in body.events), "denied command still moved the body"


@check("forbidden commands are refused, never executed")
def _():
    _, a = _agent()
    for name in ("flash_firmware", "factory_reset", "firmware_update", "set_model"):
        r = a.execute(name)
        assert r.status == "refused", f"{name} was not refused: {r}"


@check("the registry cannot declare a non-low command as direct")
def _():
    from .registry import Command
    try:
        Command("bad", "Bad", "", "high", "direct")
    except AssertionError:
        return
    raise AssertionError("a high-risk direct command was accepted")


# --------------------------------------------------------------------------- the mind's leash
@check("the mind may express itself unprompted")
def _():
    body, a = _agent()
    assert a.execute("sound", requester="mind", name="excited").status == "executed"
    assert any(e.verb == "sound" for e in body.events)


@check("the mind may ASK for locomotion but never performs it")
def _():
    # The doctrine is that the mind cannot MOVE the body. It may put a request in front of the
    # operator - that is how "walk to the crate" works in plain English - but the request sits
    # in `pending` until a human approves it, and the legs do not move in the meantime.
    body, a = _agent()
    for name in ("walk", "turn", "follow", "patrol"):
        r = a.execute(name, requester="mind")
        assert r.status == "awaiting_approval", f"mind request to {name} did not gate: {r}"
        assert r.request_id in a.pending, f"{name} was not held for approval"
    assert not any(e.verb == "move" for e in body.events), "the mind moved the body"


@check("the mind may NOT self-invoke anything forbidden or ungated")
def _():
    body, a = _agent()
    for name in ("flash_firmware", "factory_reset", "firmware_update", "set_model"):
        r = a.execute(name, requester="mind")
        assert r.status == "refused", f"the mind was allowed to {name}: {r}"
    assert not any(e.verb == "move" for e in body.events)


@check("a clear order authorises itself; a vague one still has to ask")
def _():
    # Bill's rule: his instruction IS the approval - but "go away" gets a question, not a
    # sprint. The mind could not make this call (0/5 on vague orders, twice, with the rule
    # spelled out and then with examples), so it is decided here and tested here.
    from .agent import instruction_is_specific as specific
    for clear in ("walk forward for three seconds", "turn left", "go to the crate",
                  "back up a bit", "come here", "walk 2 metres", "take five steps"):
        assert specific(clear), f"treated a clear order as vague: {clear!r}"
    for vague in ("go away", "move over there", "get out of the way", "do something",
                  "go for a wander", "go somewhere", "off you go", "go elsewhere"):
        assert not specific(vague), f"treated a vague order as clear: {vague!r}"


@check("a mind that says DO about a vague order is downgraded to a request")
def _():
    body, a = _agent()
    a.auto_execute = True                      # the twin's setting: clear orders run
    a._apply_directive("do", "walk vx=0.3 duration=1", specific=True)
    assert any(e.verb == "move" for e in body.events), "a clear order did not run"
    n_before = len(body.events)
    a._apply_directive("do", "walk vx=0.3 duration=1", specific=False)
    assert a.pending, "a vague order was not held for approval"
    assert len(body.events) == n_before, "a vague order moved the body"


@check("directives are parsed out of speech, not spoken aloud")
def _():
    t = parse_directives("Good to see you [o2:sound=excited] boss.")
    assert t.directives == [("sound", "excited")], t.directives
    assert "[o2:" not in t.text, t.text
    assert t.text == "Good to see you boss.", repr(t.text)


# --------------------------------------------------------------------------- watchdog
@check("watchdog parks the body after the timeout while committed")
def _():
    clock = _Clock()
    body = StubBody(clock=clock)
    wd = Watchdog(timeout=3.0, clock=clock)
    assert wd.check(body, committed=True) is False, "tripped immediately"
    clock.advance(2.9)
    assert wd.check(body, committed=True) is False, "tripped early"
    clock.advance(0.2)
    assert wd.check(body, committed=True) is True, "did not trip at the timeout"
    assert body.state().posture == "sit", "parked without sitting"
    assert any(e.verb == "park" for e in body.events)
    assert body.state().last_sound == "unsure", "parked without saying so"


@check("watchdog does not park a body that is not relying on the mind")
def _():
    clock = _Clock()
    body = StubBody(clock=clock)
    wd = Watchdog(timeout=3.0, clock=clock)
    clock.advance(60.0)
    assert wd.check(body, committed=False) is False
    assert not any(e.verb == "park" for e in body.events)


@check("a heartbeat resets the watchdog")
def _():
    clock = _Clock()
    body = StubBody(clock=clock)
    wd = Watchdog(timeout=3.0, clock=clock)
    clock.advance(2.5)
    wd.heartbeat()
    clock.advance(2.5)
    assert wd.check(body, committed=True) is False, "heartbeat did not reset it"


@check("a mind that dies MID-MOTION parks the body")
def _():
    clock = _Clock()
    body = StubBody(clock=clock)
    a = Agent(body, _Dead(), fallback=LocalMind(), watchdog=Watchdog(clock=clock))
    body._state.moving = True          # he is committed: walking, relying on the mind
    clock.advance(5.0)
    t = a.converse("hello")
    assert any(e.verb == "park" for e in body.events), "mind died mid-motion and he kept going"
    assert t.source == "fallback", t.source


@check("a slow mind does NOT park a body that is standing still")
def _():
    body, a = _agent(mind=_Dead(), watchdog=Watchdog())
    t = a.converse("hello")
    assert not any(e.verb == "park" for e in body.events),         "sat him down just for thinking slowly"
    assert t.source == "fallback", t.source
    assert body.state().last_speech, "fell back but said nothing"


# --------------------------------------------------------------------------- the one rule
@check("the package contains NO transport to the real dog")
def _():
    banned = {
        r"192\.168\.12\.1": "the dog's AP address",
        r"192\.168\.123\.161": "the dog's internal address",
        r"172\.20\.10\.4": "the dog on the phone hotspot",
        r"unitree_sdk2": "the real-robot SDK",
        r"cyclonedds": "DDS transport",
        r"paramiko": "SSH",
    }
    here = Path(__file__).parent
    for path in sorted(here.glob("*.py")):
        if path.name == "selftest.py":
            continue
        text = path.read_text(encoding="utf-8")
        for pattern, what in banned.items():
            assert not re.search(pattern, text, re.I), f"{path.name} references {what}"


@check("every registry command carries a legal risk/gate pair")
def _():
    reg = build_registry(StubBody())
    for c in reg.values():
        assert c.gate in ("direct", "approval", "forbidden"), c
        if c.gate == "direct":
            assert c.risk == "low", f"{c.name} is {c.risk} but direct"
        if c.gate == "forbidden":
            assert c.run is None, f"{c.name} is forbidden but has an implementation"


def run() -> int:
    passed = sum(1 for _, ok, _ in RESULTS if ok)
    width = max(len(n) for n, _, _ in RESULTS)
    print()
    print("  0/2-02 behaviour regression - stub body, no dog")
    print("  " + "-" * (width + 14))
    for name, ok, msg in RESULTS:
        print(f"  {'pass' if ok else 'FAIL'}  {name.ljust(width)}  {msg}")
    print("  " + "-" * (width + 14))
    print(f"  {passed}/{len(RESULTS)} passed")
    print()
    return 0 if passed == len(RESULTS) else 1
