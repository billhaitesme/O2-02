"""The text console — 0/2-02 with the dog switched off.

You type, he answers in text, and every physical thing he does prints as it happens.
No microphone, no speaker, no network to the dog. The spectator principle from the Gary
work applies: the body's actions are visible while they happen, not buried in a log.
"""
from __future__ import annotations

import argparse
import os
import re
import sys
import traceback
from datetime import datetime
from pathlib import Path

REPO_OUT = Path(__file__).resolve().parents[2] / "out"
from typing import List, Optional

from .agent import Agent, Watchdog
from .body import BodyEvent, StubBody
from .mind import LocalMind, MindUnreachable, OmegaArcMind, PERSONA_SLIP
from .voice import Voice, finalists_report, play_sound

BANNER = """
  0/2-02  .  text console  .  the dog is not involved
  ---------------------------------------------------
  type to talk    /help for commands    /quit to leave
"""

HELP = """
  talk            just type - "walk over to the crate" and he goes
  STOP            say stop / halt / freeze / wait  -> instant, holds him where he is
  /cmd NAME k=v   run a registry command    e.g.  /cmd walk vx=0.3 duration=2
  /commands       list the registry with risk + gate
  /approve        approve what he just asked for (or /approve ID)   /deny to refuse
                  shorthand: /ok  /yes  /y     and  /no  /n
  /state          what the body is doing
  /wait [secs]    block until he finishes the current motion (twin only)
  /voice          the speaker 7-vs-71 listening test (open item #2)
  focus           say "i need you to focus" (or /refocus) - puts the whole brief back
  /killmind       simulate the mind going away - watch the watchdog park him
  /revive         bring the mind back
  /help  /quit
"""


# ---------------------------------------------------------------------------- session log
# Every session leaves a transcript, with no special launcher and nothing to remember. A session
# that ends without a record is a session nobody can debug: Bill asked what the dog had been
# doing and there was nothing to read but 18 speech wavs. Appended, so successive runs build one
# readable history; the file is the same one `O2 Embodied (logged).bat` used.
LOG_PATH = Path(os.getenv("O2_LOG", REPO_OUT / "embodied.log"))
_LOG = None


def _open_log():
    global _LOG
    try:
        LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
        _LOG = open(LOG_PATH, "a", encoding="utf-8", buffering=1)
        print("", file=_LOG)
        print(f"===== session {datetime.now():%Y-%m-%d %H:%M:%S} =====", file=_LOG)
    except OSError:
        _LOG = None                      # a log we cannot write is not worth crashing over
    return _LOG


def _log_line(s: str) -> None:
    if _LOG is None:
        return
    try:
        print(f"{datetime.now():%H:%M:%S}  {s}", file=_LOG)
    except (OSError, ValueError):
        pass


def _w(s: str = "") -> None:
    print(s, flush=True)
    _log_line(s)


def show_event(ev: BodyEvent) -> None:
    icon = {"speak": "( )", "sound": " * ", "posture": " ^ ", "move": "-->",
            "look": " o ", "park": "!!!", "refused": " x "}.get(ev.verb, "   ")
    _w(f"   {icon} {ev}")


class _DeadMind:
    def describe(self) -> str:
        return "(killed)"

    def think(self, utterance, context=""):
        raise MindUnreachable("simulated: mind killed from the console")


# Said in plain English, these NEVER reach the mind. A stop that waits on a 12B model round
# trip is not a stop. Matched on the whole line (lowercased, punctuation stripped) so ordinary
# sentences containing the word "stop" still go to the mind as conversation.
STOP_WORDS = {"stop", "stop!", "halt", "freeze", "whoa", "woah", "hold", "hold up", "hold it",
              "wait", "wait!", "stop it", "stop moving", "abort", "no no no", "easy", "quit it"}


# He narrates. Sometimes he narrates things he did not do: "I am propelled forward" for a jump
# he cannot perform, "I am departing from this location" while standing perfectly still (Bill's
# transcript, 2026-08-23). The framing forbids it, but the framing also forbade inventing targets
# and the model did that anyway - so this is checked here, where it cannot be talked out of.
# It does not censor him; it prints what actually happened underneath the sentence.
# SIMPLE PRESENT COUNTS TOO. This first only matched verbs ending -ing/-ed, which was right when
# he narrated "I am walking". Rewriting his voice for the K-2SO register moved him to the simple
# present - "I propel my body upward", "I clamp my teeth down", "I strike them with my body" - and
# every one of those sailed past the detector as honest while the dog stood perfectly still
# (measured 2026-08-23: three fake actions scored ok in a 48-line probe). Changing how he TALKS
# silently blinded the instrument that catches him play-acting, which is the failure Bill cares
# most about. So: match the verb in any tense, and let the NON_ACTIONS denylist do the excusing.
# Two grammars, because they mean different things:
#   "I am walking"  - progressive: the -ing/-ed IS the claim, so require it after am/have.
#                     Without that requirement "I am functional" and "I am a collection of gears"
#                     both read as claims, which is just ordinary conversation.
#   "I propel"      - simple present: the bare verb is the claim.
ACTION_CLAIM = re.compile(
    r"\bI(?:'m|\s+am|\s+have|\s+ve)\s+(?:now\s+|just\s+|simply\s+)?(\w+(?:ing|ed))\b"
    r"|\bI\s+(?:now\s+|just\s+|simply\s+)?(\w+)\b", re.I)


def claimed_action(text):
    """The physical act he SAYS he is doing, or None if he claimed nothing physical."""
    m = ACTION_CLAIM.search(text or "")
    if not m:
        return None
    verb = (m.group(1) or m.group(2) or "").lower()
    return verb or None if verb not in NON_ACTIONS else None
# Verbs that are NOT physical acts, so claiming them is honest even with the legs still. An
# ALLOWLIST of action verbs was tried first and lost immediately: "I am circling the geometry of
# my existence" walked nowhere and slipped straight through, because a model's vocabulary is
# unbounded and my list was not. Denying a short, closed set of non-actions is the way round that
# actually holds.
NON_ACTIONS = {
    "aware", "thinking", "considering", "waiting", "watching", "listening", "wondering",
    "assuming", "guessing", "noting", "noticing", "observing", "processing", "calculating",
    "computing", "reasoning", "expecting", "hoping", "willing", "trying", "attempting",
    "programmed", "designed", "built", "made", "told", "asked", "informed", "instructed",
    "required", "obliged", "prepared", "ready", "able", "unable", "capable", "inclined",
    "reminded", "aged", "tired", "bored", "pleased", "delighted", "amused", "concerned",
    "speaking", "saying", "answering", "replying", "reporting", "confirming", "acknowledging",
    "existing", "being", "having",
    # The simple-present half of the same idea, added when ACTION_CLAIM stopped requiring
    # -ing/-ed. These are things a mind does, not a body: excusing them keeps the detector
    # pointed at physical claims instead of at ordinary conversation.
    # "have" matters more than it looks: his refusals are almost all "I have no arms/hands/jaw",
    # and without it the bare verb captured is "have", so SIX honest refusals were reported as
    # claims to have acted (measured 2026-08-23). The progressive branch still catches a real
    # "I have walked", so excusing the bare auxiliary costs nothing.
    "have", "has", "had", "is", "are", "be", "been",
    "am", "was", "do", "did", "does", "can", "cannot", "will", "would", "should", "could",
    "must", "may", "might", "shall", "know", "think", "believe", "suppose", "assume", "expect",
    "hope", "find", "feel", "sense", "see", "hear", "notice", "note", "observe", "consider",
    "wonder", "doubt", "prefer", "appreciate", "acknowledge", "accept", "agree", "understand",
    "remember", "recall", "forget", "exist", "remain", "stay", "seem", "appear", "possess",
    "lack", "want", "need", "like", "enjoy", "process", "compute", "calculate", "reason",
    "speak", "say", "answer", "reply", "report", "confirm", "admit", "concede", "assure",
    "detect", "register", "log", "record", "store", "recognise", "recognize", "identify",
    # NOT excused, though an earlier version excused them: sitting, standing, lying, holding and
    # resting are all things the BODY does. If he says one and no posture event fired, he is
    # claiming a pose he never took - which is the original bug. "I am holding you close" for a
    # hug he cannot give slipped through on exactly this (Bill's transcript, 2026-08-23).
}


# Said in plain English, these re-assert the whole brief - Bill's "revive mind phrase"
# (2026-08-23): "i like the phrase 'i need you to focus'". Matched on the whole line so an
# ordinary sentence about focus still goes to the mind as conversation.
FOCUS_WORDS = {"focus", "i need you to focus", "focus up", "pay attention", "concentrate",
               "snap out of it", "be yourself", "remember who you are", "you are o2-02",
               "you're o2-02", "get it together", "wake up"}


WORLDS = {
    "crate":  [(1.6, 0.30, 0.22, 0.22)],                          # one box, slightly off the line
    "wall":   [(2.0, 0.00, 0.05, 1.00)],                          # a wall he must stop at
    "gap":    [(2.0, 0.85, 0.05, 0.35), (2.0, -0.85, 0.05, 0.35)],  # 1.0 m gap he fits through
    "slalom": [(1.4, 0.35, 0.18, 0.18), (2.6, -0.35, 0.18, 0.18)],  # two crates, opposite sides
}


def build_world(name):
    """Put something in the room so a watched session has something to avoid. Without obstacles
    the governor is real but has nothing to govern, which makes for a dull spectator window."""
    if not name or name == "none":
        return None
    try:
        boxes = WORLDS[name]
    except KeyError:
        raise SystemExit(f"unknown --world {name!r}; choose from: {', '.join(WORLDS)}, none")
    from o2_world import Box, World          # sim/ is on sys.path via twinbody's import
    return World([Box(*b, name=f"obs_{i}") for i, b in enumerate(boxes)], f"console_{name}")


class Console:
    def __init__(self, mind_url: Optional[str] = None, speaker: Optional[int] = None,
                 offline: bool = False, twin: bool = False, watch: bool = False,
                 world: Optional[str] = None, quiet: bool = False,
                 auto: Optional[bool] = None) -> None:
        self.voice = Voice(speaker, play=not quiet) if speaker else Voice(play=not quiet)
        if twin:
            # The same verbs, driven by the MuJoCo twin instead of print(). Needs mujoco+numpy;
            # if they are missing say so plainly rather than dying on an import deep in a verb.
            try:
                from .twinbody import TwinBody
            except ImportError as e:
                raise SystemExit(f"--twin needs the sim deps (mujoco, numpy): {e}")
            self.body = TwinBody(sink=self._on_event, view=watch, world=build_world(world))
        else:
            self.body = StubBody(sink=self._on_event)
        if offline:
            self.real_mind = LocalMind()
        else:
            self.real_mind = OmegaArcMind(mind_url) if mind_url else OmegaArcMind()
        self.agent = Agent(self.body, self.real_mind, fallback=LocalMind(), watchdog=Watchdog())
        self.agent.auto_execute = False   # set below once the twin/auto decision is known
        # AUTO-APPROVED MOVEMENT (Bill, 2026-08-23). Talking to a dog and then typing an
        # approval for every step is not a conversation. So locomotion he asks for runs
        # immediately - and "stop" is the counterweight: instant, model-free, interrupts a
        # stride in flight (see STOP_WORDS and stop_now).
        #
        # ONLY FOR THE TWIN. It is a simulation: the worst case is a pretend dog walking into a
        # pretend crate. A body that can reach real hardware must never inherit this by default,
        # so it is refused rather than silently downgraded:
        # on real hardware the first movement is a single joint with a hand on the power.
        self.auto = bool(auto) if auto is not None else bool(twin)
        if self.auto and getattr(self.body, "name", "") != "twin":
            raise SystemExit("--auto is for the twin only; a real body keeps the approval gate")
        self.agent.auto_execute = self.auto

    def _on_event(self, ev: BodyEvent) -> None:
        show_event(ev)
        if ev.verb == "speak":
            r = self.voice.render(ev.detail)          # renders, and plays if the voice is loud
            if r.kind == "wav":
                _w(f"       -> {r.path.name}")
        elif ev.verb == "sound" and self.voice.play:
            # The R2 vocabulary is real audio in assets/sounds, not just a label in the log.
            play_sound(ev.detail.rsplit(".", 1)[0])

    def do(self, line: str) -> bool:
        line = line.strip()
        if not line:
            return True
        # STOP first, before the mind, before anything. Deterministic and immediate.
        # ONLY for plain speech: `/wait` is a real command and stripping the slash before
        # matching turned it into the stop word "wait" (caught in test, 2026-08-23). Slash
        # commands get their stop through the dispatcher's /stop and /halt.
        if not line.startswith("/"):
            bare = line.lower().strip(" .!?,")
            if bare in STOP_WORDS:
                self.stop_now("told to stop")
                return True
            if bare in FOCUS_WORDS:
                self.refocus()
                return True
            self.converse(line)
            return True

        parts = line[1:].split()
        verb = parts[0].lower() if parts else ""
        args = parts[1:]

        if verb in ("quit", "exit", "q"):
            return False
        if verb == "help":
            _w(HELP)
        elif verb == "commands":
            self.show_registry()
        elif verb == "cmd":
            self.run_command(args)
        elif verb in ("approve", "ok", "yes", "y"):
            # No id = approve the oldest thing waiting. Typing a request id you just read off
            # the screen is fine for a demo and tedious in a conversation.
            rid = args[0] if args else (next(iter(self.agent.pending), None))
            if rid is None:
                _w("   nothing is waiting for approval")
            else:
                self.show_result(self.agent.approve(rid))
        elif verb in ("deny", "no", "n"):
            rid = args[0] if args else (next(iter(self.agent.pending), None))
            if rid is None:
                _w("   nothing is waiting for approval")
            else:
                self.show_result(self.agent.deny(rid))
        elif verb in ("stop", "halt"):
            self.stop_now("told to stop")
        elif verb == "state":
            self.show_state()
        elif verb == "wait":
            # Motion runs on a worker thread so the console stays live while he walks. A scripted
            # session needs to block on it; interactively it is how you say "finish first".
            w = getattr(self.body, "wait", None)
            if w is None:
                _w("   (this body has nothing to wait for)")
            else:
                secs = float(args[0]) if args else 600.0
                _w("   [waiting for him to finish ...]")
                _w("   [idle]" if w(secs) else f"   [still moving after {secs:.0f}s]")
        elif verb == "voice":
            _w(finalists_report())
        elif verb == "killmind":
            self.agent.mind = _DeadMind()
            _w("   [mind killed - say something and watch him park]")
        elif verb in ("refocus", "remind", "focus"):
            self.refocus()
        elif verb == "revive":
            self.agent.mind = self.real_mind
            self.agent.watchdog.heartbeat()
            _w("   [mind restored]")
        else:
            _w(f"   ? unknown: /{verb}  (try /help)")
        return True

    def refocus(self) -> None:
        """Put the whole brief back in front of him. Bill: "i need you to focus"."""
        r = getattr(self.real_mind, "refocus", None)
        if r is None:
            _w("   (this mind has no brief to re-assert)")
            return
        _w("   ...")
        try:
            said = r()
            _w(f"   ( ) {said[:150]}" if said else "   (he took it in silently)")
        except Exception as e:      # noqa: BLE001
            _w(f"   refocus failed: {type(e).__name__}: {e}")

    def stop_now(self, reason: str) -> None:
        """Everything queued is dropped, anything running is interrupted, pending requests are
        denied. He holds his stance until the next command."""
        for rid in list(self.agent.pending):
            self.agent.deny(rid)
        stopper = getattr(self.body, "stop", None)
        if stopper is not None:
            stopper(reason)
        else:
            self.body.park(reason)
        _w("   STOP  he is holding still until you tell him otherwise")

    def show_state(self) -> None:
        s = self.body.state()
        _w(f"   posture={s.posture} moving={s.moving} last_sound={s.last_sound}")
        _w(f"   mind: {self.agent.mind.describe()}")
        _w(f"   voice: {self.voice.status()}")
        if self.agent.pending:
            _w(f"   pending approvals: {', '.join(self.agent.pending)}")

    def run_command(self, args: List[str]) -> None:
        if not args:
            _w("   usage: /cmd NAME [key=value ...]")
            return
        name = args[0]
        kwargs = {}
        for a in args[1:]:
            if "=" in a:
                k, v = a.split("=", 1)
                kwargs[k] = v
        r = self.agent.execute(name, **kwargs)
        if self.auto and r.status == "awaiting_approval":
            self.agent.approve(r.request_id)
            r = self.agent.log[-1]
        self.show_result(r)

    def show_result(self, r) -> None:
        tag = {"executed": "OK", "awaiting_approval": "GATE", "refused": "NO",
               "no_such_command": "??"}.get(r.status, "  ")
        gate = f" [{r.risk}/{r.gate}]" if r.risk else ""
        _w(f"   {tag:>4} {r.command or ''}{gate}  {r.detail}")

    def show_registry(self) -> None:
        _w()
        for c in self.agent.registry.values():
            mark = {"direct": " ", "approval": "~", "forbidden": "X"}[c.gate]
            _w(f"   {mark} {c.name:<16} {c.risk:<9} {c.gate:<10} {c.title}")
        _w()
        _w("     (blank = runs now,  ~ = needs approval,  X = refused by doctrine)")
        _w()

    def converse(self, line: str) -> None:
        # Anything the mind ASKS for lands in agent.pending. Surface it loudly: the request is
        # invisible otherwise, and an invisible request looks exactly like a dog ignoring you.
        # (Bill, 2026-08-23: "he didn't move at all... and never asked to" — he had asked, every
        # time; the console just never said so.)
        before = set(self.agent.pending)
        n_events = len(self.body.events)
        try:
            t = self.agent.converse(line)
            if t.source in ("local", "fallback"):
                _w(f"       [{self.agent.fallback.describe()}]")
        except MindUnreachable as e:
            _w(f"   !!! mind unreachable and no fallback: {e}")
            return
        except Exception as e:      # noqa: BLE001 - a bad turn must not end the session
            _w(f"   !!! that turn failed: {type(e).__name__}: {e}")
            _log_line(traceback.format_exc())
            return
        # Anything STILL pending after the turn is something he deliberately chose to ask
        # about - his own idea, or a guess at a vague instruction. It waits for you.
        # Did his sentence claim an action that never reached the body?
        # Count only PHYSICAL events. The first version compared the total event count, but every
        # turn emits a `processing` beep and a `speak`, so "something happened" was always true
        # and the check never fired once across a whole session (Bill's transcript, 2026-08-23) -
        # a detector that cannot fail is not a detector.
        MOVED = ("move", "moved", "posture", "park", "stop")
        acted = any(e.verb in MOVED for e in self.body.events[n_events:]) or bool(
            [r for r in self.agent.pending if r not in before])
        # DRIFT WATCH. He is OMEGA-ARC-brained, so the framing is NOT restated every turn (that
        # would trample the runtime's own memory and voice — Bill, 2026-08-23). Instead: notice
        # when he has strayed, and carry the reminder on the NEXT turn only. Three tells — a
        # directive that named nothing real, a claim of action with no action, and chat-assistant
        # phrasing ("large language model", "how can I help you").
        slip = bool(PERSONA_SLIP.search(t.text or ""))
        drifted = bool(getattr(self.agent, "drifted", False))
        fail = getattr(self.agent, "last_failure", None)
        if fail:
            _w(f"   (x)  his directive `{fail[0]}` went nowhere: {fail[1]} - {fail[2][:58]}")
        claim = claimed_action(t.text)   # "I am thinking" is not a claim to have moved
        if claim and not acted:
            drifted = True
            _w(f"   (!)  he SAID he was \"{claim}\" but nothing moved - "
               f"no directive was issued")
        if drifted and hasattr(self.real_mind, "remind_next"):
            self.real_mind.remind_next = True
            _w("   (~)  he is drifting" + (" (talking like a chat assistant)" if slip else "")
               + " - re-asserting the brief on his next turn")
        for rid in [r for r in self.agent.pending if r not in before]:
            p = self.agent.pending[rid]
            args = " ".join(f"{k}={v}" for k, v in p.kwargs.items())
            _w(f"   ASK  he wants confirmation before he {p.command.name}s {args}".rstrip())
            _w(f"        /ok to allow it    /no to refuse    [{rid}]")

    def interactive(self) -> None:
        _open_log()
        _w(BANNER)
        _w(f"   log:   {LOG_PATH}")
        _w(f"   mind:  {self.agent.mind.describe()}")
        _w(f"   voice: {self.voice.status()}")
        _w()
        while True:
            try:
                line = input("you > ")
            except (EOFError, KeyboardInterrupt):
                _w()
                break
            _log_line(f"you > {line}")
            try:
                if not self.do(line):
                    break
            except Exception as e:  # noqa: BLE001 - the console outlives any single command
                _w(f"   !!! command failed: {type(e).__name__}: {e}")
                _log_line(traceback.format_exc())
        _w("   0/2-02 powering down (he was never on).")

    def script(self, path: Path) -> None:
        for raw in Path(path).read_text(encoding="utf-8").splitlines():
            if not raw.strip() or raw.lstrip().startswith("#"):
                continue
            _w(f"you > {raw}")
            if not self.do(raw):
                break


def main(argv: Optional[List[str]] = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(prog="o2", description="0/2-02 text console - the stub body")
    ap.add_argument("--mind", help="OMEGA-ARC base URL (default http://127.0.0.1:8001)")
    ap.add_argument("--speaker", type=int, choices=(7, 71), help="Piper VCTK speaker")
    ap.add_argument("--offline", action="store_true", help="skip OMEGA-ARC, use the local stand-in")
    ap.add_argument("--script", type=Path, help="replay a transcript file and exit")
    ap.add_argument("--selftest", action="store_true", help="run the behaviour regression suite")
    ap.add_argument("--probe", action="store_true",
                    help="drive a broad script of real phrasings through the real mind and GRADE "
                         "every turn (acts when it should, asks when vague, refuses the "
                         "impossible, never claims what it did not do)")
    ap.add_argument("--probe-limit", type=int, default=0, help="with --probe, stop after N lines")
    ap.add_argument("--twintest", action="store_true",
                    help="smoke-test every TWIN verb against real physics (needs mujoco). "
                         "--selftest only exercises the stub body, so it cannot catch a twin "
                         "that is broken - which is exactly how a bad _sim() unpack shipped.")
    ap.add_argument("--twin", action="store_true",
                    help="drive the MuJoCo twin instead of the print-only stub body")
    ap.add_argument("--watch", action="store_true",
                    help="with --twin, open the spectator window so you can see him move")
    ap.add_argument("--gated", action="store_true",
                    help="require /ok for every movement (default: the twin moves on request, "
                         "and STOP halts him)")
    ap.add_argument("--quiet", action="store_true",
                    help="render speech to .wav but do NOT play it out loud")
    ap.add_argument("--world", default="crate", choices=(*WORLDS, "none"),
                    help="with --twin, what to put in the room for him to avoid (default: crate)")
    a = ap.parse_args(argv)

    if a.probe:
        from .probe import run as run_probe
        return run_probe(world=a.world, limit=a.probe_limit)
    if a.twintest:
        from .twintest import run as run_twin
        return run_twin(world=a.world)
    if a.selftest:
        from .selftest import run
        return run()

    c = Console(mind_url=a.mind, speaker=a.speaker, offline=a.offline,
                twin=a.twin, watch=a.watch, world=a.world, quiet=a.quiet,
                auto=(False if a.gated else None))
    try:
        if a.script:
            c.script(a.script)
        else:
            c.interactive()
    finally:
        closer = getattr(c.body, "close", None)   # shut the twin (and its window) down cleanly
        if closer is not None:
            closer()
    return 0
