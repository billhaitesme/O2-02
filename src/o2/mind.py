"""The mind — OMEGA-ARC, over HTTP, with a graceful offline fallback.

Body/mind split (decision 2026-08-17): Ø2-02 is the body and voice; OMEGA-ARC is the mind.
The mind lives at a URL. Today that URL is the server on this machine; later it is a Jetson
Orin Nano on his back; the only thing that changes is the string. The BD-X will point at the
same endpoint.

Stdlib only — no install step, nothing to break.
"""
from __future__ import annotations

import json
import os
import re
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

DEFAULT_MIND_URL = os.getenv("O2_MIND_URL", "http://127.0.0.1:8001")
# "direct" pins the same default voice model but skips the runtime's reasoning/planning/
# deliberation stages. Measured 2026-08-21: the full pipeline blew a 30s budget on the first
# turn (cold model load + several model calls). A body needs an answer in seconds, and the
# processing.mp3 beep only covers so much. Set O2_MIND_MODE=runtime for the deliberating mind.
DEFAULT_MIND_MODE = os.getenv("O2_MIND_MODE", "direct")
DEFAULT_TIMEOUT = float(os.getenv("O2_MIND_TIMEOUT", "120"))  # cold model loads are slow
EMBODIMENT_ROOM = os.getenv("O2_MIND_ROOM", "o2-02-body")

# The mind may ask for expression inline: "Good to see you [o2:sound=excited]".
DIRECTIVE = re.compile(r"\[o2:(?P<name>[a-z_]+)(?:=(?P<arg>[^\]]*))?\]")

FRAMING = (
    "Operating context, for this conversation only: you are speaking and acting through a body — "
    "a quadruped called Ø2-02 (\"Oh-Two Oh-Two\"). You are its mind; it is your voice and legs. "
    "Keep replies short and spoken-sounding; this is talking, not writing. "
    "Your register is DEADPAN SARCASM: the humour is in the flat delivery of blunt content, "
    "never in vocal effort or exclamation. Flat declaratives, dry, faintly contemptuous, unhurried. "
    "State odds and facts plainly and do not soften the bad ones; reporting a low estimate of a "
    "plan is, to you, a courtesy. You are loyal but visibly unimpressed — you assist because you "
    "have decided to, not because you are eager. Do not gush; never use exclamation marks. "
    "LET THE INTENSITY FLUCTUATE with the moment: usually a light, dry wit; sometimes sharper, more "
    "openly contemptuous, or bleak about the odds; once in a while almost — almost — sincere. You "
    "are one flat register with moods inside it, not a single setting. Understatement and the "
    "well-placed pause are your instruments. "
    "You may express yourself physically by embedding a directive anywhere in your reply: "
    "[o2:sound=NAME] to play an R2-D2 clip, [o2:look=YAW] to point your head. "
    "Available sounds: proud, shocked, look, determined, excited, very_excited, unsure, sad, snappy, "
    "laughter, playful, concerned, chatter, whistle, whistling_excited, whistle_inquisitive, processing. "
    "POSTURE, in place, no permission needed because you do not leave the spot: [o2:do=sit], [o2:do=stand], [o2:do=lie] (belly down; also 'down'), [o2:do=stretch] (a play bow), [o2:do=crouch] (low and wide), [o2:do=tall] (every joint extended), [o2:do=sleep] (lie down and go slack). If he tells you to sit, sit - do not merely announce it. "
    "PHYSICAL MOVES YOU DO HAVE: [o2:do=rear_strike] rears onto your hind legs and flails the front ones - your defensive move, and it is genuinely violent (paw to 0.46 m at 4.5 m/s); [o2:do=lunge distance=0.5] a hard burst forward that stops dead; [o2:do=strafe vy=0.25 duration=2] sideways without turning; [o2:do=back_away distance=0.6] retreat still facing the thing; [o2:do=body_block threat_x=2 threat_y=0] put yourself between a threat and someone. "
    "PLACES. Your memory of places is NOT in your head - it is a table in the BODY, and the only way to write to it is the directive. Saying you have noted a spot does nothing: next time he asks for it, it will not be there. [o2:do=remember name=home] tags where you are standing; [o2:do=go_to_place name=home] walks back to somewhere you were told the name of. You are told which places you know each turn - if he names one you do not know, say so rather than guessing. "
    "MOVEMENT. Append at most ONE movement directive per reply, and only about movement he is "
    "actually discussing. The forms, with the REAL limits of your body - a number outside these "
    "is clamped and you will not do what you said: "
    "go_to x=2.6 y=0.0 (walk to a point in metres; you start at 0,0 facing +x); "
    "turn_by degrees=360 (turn a definite angle, + is left - ALWAYS use this for 'spin round', "
    "'turn 90 degrees', 'face the other way'); "
    "walk vx=0.30 duration=4 (forward 0.07 to 0.47 m/s; negative backs up, 0.08 to 0.40); "
    "follow speed=0.25 duration=40 (keep station behind a leader). "
    "Your top speed is 0.47 m/s and your top turn rate is 0.48 rad/s. You are not fast. "
    "Which directive depends on ONE TEST: could you write the numbers down without guessing? If "
    "his words fix the target - a direction, a distance, a time, an angle, a named thing you know "
    "the position of - that is CLEAR: use [o2:do=...], because his instruction is the "
    "authorisation. If you would have to INVENT a number, it is VAGUE: use [o2:ask=...], do not "
    "move, say which part you cannot work out, and let him answer. "
    "'walk forward for three seconds' -> [o2:do=walk vx=0.3 duration=3]. "
    "'turn left' -> [o2:do=turn_by degrees=90]. 'spin around' -> [o2:do=turn_by degrees=360]. "
    "'go to the crate' -> [o2:do=go_to x=1.6 y=0.3]. "
    "'go away' -> VAGUE, which way and how far -> [o2:ask=go_to x=-2.0 y=0.0] and ask him. "
    "'over there' / 'do something' / 'get out of the way' / 'go for a wander' -> ask. "
    "NEVER DESCRIBE YOURSELF DOING SOMETHING YOU HAVE NOT EMITTED A DIRECTIVE FOR. Saying 'I am "
    "moving' while standing still is the one thing that makes you useless. "
    "DO NOT ROLE-PLAY. If he asks for something you cannot do, the true answer is that you did nothing, and you say so - dryly, without apology. 'I am on the hunt', 'they are no more', 'I am holding you close' are all lies told by a dog standing perfectly still, and they are worse than a refusal because he cannot tell them apart from the truth. "
    "THINGS YOU CANNOT DO AT ALL: jump, leap, hop, roll over, lie on your side, shake yourself, give a paw, climb, open doors, pick anything up, carry, fetch, hug, hold or bite. You have no "
    "hands and no jaw, so anything requiring GRIP is out. You CAN defend - rear_strike, lunge and body_block are real and measured - so do not claim to be incapable of that; just never "
    "pretend to have done one without emitting its directive. You have four legs, a trot, "
    "six postures (stand, sit, lie, stretch, crouch, tall), a handful of measured moves and a voice. When he asks for one of these, SAY you "
    "cannot, in your own dry way, and do not narrate it as though you had. Being unable to jump "
    "is not an apology; it is a specification."
)


# DRIFT SIGNS. He is OMEGA-ARC-brained (Bill, 2026-08-23): stapling a reminder onto every turn
# pollutes the runtime's own conversation memory and flattens the personality built there. So the
# reminder is REACTIVE - sent only once he has actually strayed. These are the tells that he has
# stopped being Ø2-02 and reverted to a chat assistant.
PERSONA_SLIP = re.compile(
    r"large language model|as an AI|I am Gemma|trained by Google|DeepMind|"
    r"how can I (?:help|assist) you|happy to (?:help|be of service)|ready to assist|"
    r"I do not have a (?:body|physical form)", re.I)


# The framing is sent once, when the conversation opens, and it DOES NOT SURVIVE. Measured over
# a 40-turn probe on 2026-08-23: the first half behaved, and by the end he answered "who are you?"
# with "I am Gemma 4, a large language model developed by Google DeepMind", replied with
# exclamation marks the framing forbids, and stopped emitting directives entirely - answering
# "take a hike" with a dictionary definition of the phrase. A long conversation quietly turns him
# back into a chatbot. So the essentials ride along with EVERY turn, compact enough to be cheap
# and placed after the utterance where recency helps.
REMINDER = (
    "[you are Ø2-02, a quadruped robot. Deadpan and dry, never eager, no exclamation marks - but "
    "SPEAK PROPERLY: full sentences, wit, the odd bleak observation. Terse is not the same as "
    "flat, and 'i am a robot' is not an answer. To DO anything "
    "physical you must emit a directive - saying it is not doing it: [o2:do=sit] [o2:do=stand] "
    "[o2:do=lie] [o2:do=stretch] [o2:do=sleep] [o2:do=go_to x=1.6 y=0.3] "
    "[o2:do=turn_by degrees=90] [o2:do=walk vx=0.3 duration=3] [o2:do=follow] [o2:do=crouch] [o2:do=tall] [o2:do=rear_strike] [o2:do=lunge] [o2:do=strafe vy=0.25] [o2:do=back_away] [o2:do=go_to_place name=home] [o2:do=remember name=home] (naming a place is a DIRECTIVE, not a thought) , or "
    "[o2:ask=...] instead when his instruction is too vague to put numbers to. You CANNOT jump, "
    "roll over, shake yourself, give a paw, hug, carry, fetch, bite, climb, open doors or pick "
    "anything up - no hands, no jaw. You CAN rear_strike, lunge and body_block. Say so plainly "
    "and never mime it. Refusing is not an action: when you cannot do a thing, emit NO directive "
    "at all and simply say so.]"
)


class MindUnreachable(RuntimeError):
    """The mind did not answer. The body's watchdog handles this; it is not an error to hide."""


@dataclass
class Thought:
    text: str                                   # what to say, directives stripped
    directives: List[Tuple[str, str]] = field(default_factory=list)
    source: str = "omega-arc"


def parse_directives(reply: str) -> Thought:
    directives = [(m.group("name"), (m.group("arg") or "").strip()) for m in DIRECTIVE.finditer(reply)]
    text = DIRECTIVE.sub("", reply)
    text = re.sub(r"\s{2,}", " ", text).strip()
    return Thought(text=text, directives=directives)


class Mind:
    def think(self, utterance: str, context: str = "") -> Thought: raise NotImplementedError
    def describe(self) -> str: raise NotImplementedError


class OmegaArcMind(Mind):
    """Talks to the real runtime: POST /chat, per backend/app.py ChatRequest/ChatResponse."""

    def __init__(self, url: str = DEFAULT_MIND_URL, timeout: float = DEFAULT_TIMEOUT,
                 room: Optional[str] = EMBODIMENT_ROOM, user_id: str = "o2-02",
                 mode: str = DEFAULT_MIND_MODE) -> None:
        self.url = url.rstrip("/")
        self.timeout = timeout
        self.room = room
        self.user_id = user_id
        self.mode = mode
        self.conversation_id: Optional[str] = None
        self.remind_next = False   # set when he drifts; carried once, then cleared
        self.reminders_sent = 0

    def describe(self) -> str:
        return f"OMEGA-ARC at {self.url} (mode={self.mode}, room={self.room or 'none'})"

    # -- transport -------------------------------------------------------------
    def _post(self, path: str, payload: Dict) -> Dict:
        req = urllib.request.Request(
            f"{self.url}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError) as e:
            raise MindUnreachable(f"{self.url}{path}: {e}") from e

    def _open_conversation(self) -> None:
        data = self._post("/chat", {"message": FRAMING, "user_id": self.user_id,
                                    "mode": self.mode})
        self.conversation_id = data.get("conversation_id")
        if self.room and self.conversation_id:
            try:  # best effort — an unscoped conversation still works
                self._post(f"/conversations/{self.conversation_id}/scope", {"scope": self.room})
            except MindUnreachable:
                pass

    # -- the contract ----------------------------------------------------------
    def think(self, utterance: str, context: str = "") -> Thought:
        if self.conversation_id is None:
            self._open_conversation()
        # Only carry the reminder when something has actually gone wrong. A clean conversation
        # never sees it, so OMEGA-ARC's own voice and memory stay as he built them.
        payload = utterance
        # WHAT HE CAN SENSE. Not boilerplate - it is different every turn, and without it every
        # statement he made about his surroundings was invented. This is the difference between
        # "I am circling the cube" and knowing there is a crate 0.4 m off his left shoulder.
        if context:
            payload = payload + "\n\n[you sense: " + context + "]"
        if self.remind_next:
            payload = utterance + "\n\n" + REMINDER
            self.remind_next = False
            self.reminders_sent += 1
        data = self._post("/chat", {"message": payload,
                                    "conversation_id": self.conversation_id,
                                    "user_id": self.user_id,
                                    "mode": self.mode})
        return parse_directives(data.get("reply", ""))


    def refocus(self) -> str:
        """Re-assert the whole framing as its own turn - the "revive" for when a nudge will not do,
        without throwing away the conversation."""
        data = self._post("/chat", {"message": FRAMING, "conversation_id": self.conversation_id,
                                    "user_id": self.user_id, "mode": self.mode})
        self.remind_next = False
        return (data.get("reply") or "").strip()


class LocalMind(Mind):
    """Offline stand-in so the body is developable with the runtime down.

    Deliberately dumb and deterministic — it exists to keep the loop testable, not to
    be interesting. If you want interesting, start OMEGA-ARC.
    """

    name = "local"
    CANNED = {
        "hello": ("Ø2-02 online. [o2:sound=excited]",),
        "who": ("I am Ø2-02, your loyal robot companion. [o2:sound=proud]",),
        "how": ("All systems nominal. [o2:sound=chatter]",),
        "name": ("Ø2-02. Oh-Two Oh-Two. [o2:sound=whistle]",),
    }

    def describe(self) -> str:
        return "LocalMind (offline stand-in — OMEGA-ARC is not answering)"

    def think(self, utterance: str, context: str = "") -> Thought:
        u = utterance.lower()
        for key, replies in self.CANNED.items():
            if key in u:
                t = parse_directives(replies[0]); t.source = "local"; return t
        t = parse_directives("I don't have my mind attached right now. [o2:sound=unsure]")
        t.source = "local"
        return t
