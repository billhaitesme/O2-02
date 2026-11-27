"""Voice - rendered to files, and (since 2026-08-22) played out loud on request.

Bill, 2026-08-21: *"i'm also not currently in an environment that i can be using voice
commands outloud, or hearing a response outloud."* So this module writes `.wav` artifacts.
Bill, 2026-08-22, reversing it: *"its fine, i can just lower the volume. let it play, i can
mute if i need to."* So playback exists now, but it is OPT-IN (`Voice(play=True)`) and the
files are still always written - the artifact is the product, the sound is a convenience.

Playback is stdlib `winsound`, which is WAV-only and Windows-only, so the R2 clips ship as
`.wav` beside their `.mp3` (see `assets/sounds/`). No audio dependency, nothing to install,
and on a non-Windows box it degrades to silence rather than an ImportError.

TWO-TIER VOICE, mirroring the two-tier brain (2026-08-21). The body/mind split means speech
does not have to be synthesised on the dog: OMEGA-ARC has a real GPU, so the *mind* can render
audio and hand the body a wav to play. That opens the good models. The dog keeps a small local
voice for when the link is down - the same shape as the watchdog.

    tier 1 (mind side)   Kokoro-82M, or Chatterbox when a directed performance is wanted
    tier 2 (on the dog)  Kokoro-82M again - 82M params, ONNX, CPU, faster than real time,
                         so it plausibly replaces Piper on the RK3588 outright
    tier 3 (fallback)    write the line as .txt and carry on; voice is an output format,
                         not a dependency

Backends are tried in order and the first one that works wins. Nothing here fails the loop.
"""
from __future__ import annotations

import os
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

REPO = Path(__file__).resolve().parents[2]
OUT = Path(os.getenv("O2_OUT", REPO / "out" / "voice"))

# The April finalists. Kept for reference; superseded by the Kokoro work 2026-08-21.
FINALISTS = {7: REPO / "assets" / "voice" / "vctk_speaker7_final.wav",
             71: REPO / "assets" / "voice" / "vctk_speaker71_final.wav"}
DEFAULT_SPEAKER = int(os.getenv("O2_SPEAKER", "7"))

# Kokoro British male voices. Verified 2026-08-21 (second pass, after fixing an F0 tracker
# that railed at fmax): bm_george 141 Hz and stable; bm_fable ~114-124 Hz, content-dependent.
# The real difference is CADENCE, not pitch - bm_fable pauses 31-38% of a line (halting,
# fussy), bm_george 19-23% (even, deadpan).
KOKORO_DIR = REPO / "voice" / "kokoro"
KOKORO_MODEL = KOKORO_DIR / "kokoro-v1.0.onnx"
KOKORO_VOICES = KOKORO_DIR / "voices-v1.0.bin"
# CHOSEN 2026-08-21 by Bill, from the delivery sweep: bm_george, deadpan register.
# Speed 0.9 is not a guess - it is the exact setting of the sample he picked
# (P_deadpan_george_measured = deadpan line, bm_george, speed 0.9).
KOKORO_VOICE = os.getenv("O2_KOKORO_VOICE", "bm_george")
KOKORO_SPEED = float(os.getenv("O2_KOKORO_SPEED", "0.9"))
BACKEND = os.getenv("O2_VOICE_BACKEND", "auto")     # auto | kokoro | piper | text

TEST_SENTENCE = "I am Oh-Two Oh-Two, your loyal robot companion. How may I assist you today?"


def find_piper() -> Optional[Path]:
    env = os.getenv("O2_PIPER_EXE")
    if env and Path(env).exists():
        return Path(env)
    for cand in (REPO / "voice" / "piper" / "piper.exe", REPO / "voice" / "piper" / "piper"):
        if cand.exists():
            return cand
    found = shutil.which("piper")
    return Path(found) if found else None


def find_piper_model() -> Optional[Path]:
    env = os.getenv("O2_PIPER_MODEL")
    if env and Path(env).exists():
        return Path(env)
    for cand in REPO.glob("voice/piper-voices/en_GB-vctk-medium.onnx"):
        return cand
    return None


def kokoro_ready() -> bool:
    return KOKORO_MODEL.exists() and KOKORO_VOICES.exists()


SOUND_DIR = REPO / "assets" / "sounds"


def play_file(path, wait: bool = False) -> bool:
    """Play a WAV. Async by default so a beep never blocks the loop that emitted it.
    Returns False (silently) when there is no way to play - a missing file, or not Windows."""
    try:
        import winsound
    except ImportError:
        return False
    p = Path(path)
    if p.suffix.lower() != ".wav" or not p.exists():
        return False
    flags = winsound.SND_FILENAME | (0 if wait else winsound.SND_ASYNC)
    try:
        winsound.PlaySound(str(p), flags)
        return True
    except RuntimeError:
        return False


def play_sound(name: str, wait: bool = False) -> bool:
    """Play one clip from the R2 vocabulary by name (`proud`, `processing`, ...)."""
    return play_file(SOUND_DIR / f"{name}.wav", wait=wait)


@dataclass
class Rendered:
    path: Path
    kind: str          # "wav" | "text"
    backend: str = ""
    note: str = ""


class Voice:
    def __init__(self, speaker: int = DEFAULT_SPEAKER, out: Path = OUT,
                 kokoro_voice: str = KOKORO_VOICE,
                 kokoro_speed: float = KOKORO_SPEED, play: bool = False) -> None:
        self.play = play
        self.speaker = speaker
        self.kokoro_voice = kokoro_voice
        self.kokoro_speed = kokoro_speed
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.n = 0
        self._kokoro = None                     # lazily loaded; the model is 311 MB
        self.piper = find_piper()
        self.piper_model = find_piper_model()
        self.backend = self._pick_backend()

    def _pick_backend(self) -> str:
        if BACKEND != "auto":
            return BACKEND
        if kokoro_ready():
            return "kokoro"
        if self.piper and self.piper_model:
            return "piper"
        return "text"

    @property
    def available(self) -> bool:
        return self.backend in ("kokoro", "piper")

    def status(self) -> str:
        if self.backend == "kokoro":
            return f"Kokoro-82M, {self.kokoro_voice} @ {self.kokoro_speed}x -> {self.out}"
        if self.backend == "piper":
            return f"Piper ({self.piper.name}, VCTK speaker {self.speaker}) -> {self.out}"
        missing = "Kokoro model" if not kokoro_ready() else "piper binary"
        return (f"no synthesiser ({missing} absent) - lines written as .txt to {self.out}. "
                f"Kokoro: put kokoro-v1.0.onnx + voices-v1.0.bin in voice/kokoro/.")


    # -- backends --------------------------------------------------------------
    def _render_kokoro(self, text: str, stem: Path) -> Optional[Rendered]:
        try:
            if self._kokoro is None:
                from kokoro_onnx import Kokoro
                self._kokoro = Kokoro(str(KOKORO_MODEL), str(KOKORO_VOICES))
            samples, sr = self._kokoro.create(text, voice=self.kokoro_voice,
                                              speed=self.kokoro_speed, lang="en-gb")
            wav = stem.with_suffix(".wav")
            self._write_wav(wav, samples, sr)
            return Rendered(wav, "wav", "kokoro")
        except Exception as e:
            return Rendered(stem.with_suffix(".txt"), "text", "kokoro", f"kokoro failed: {e}")

    def _render_piper(self, text: str, stem: Path) -> Rendered:
        wav = stem.with_suffix(".wav")
        try:
            subprocess.run([str(self.piper), "--model", str(self.piper_model),
                            "--speaker", str(self.speaker), "--output_file", str(wav)],
                           input=text.encode("utf-8"), check=True, capture_output=True)
            return Rendered(wav, "wav", "piper")
        except (subprocess.CalledProcessError, OSError) as e:
            return Rendered(stem.with_suffix(".txt"), "text", "piper", f"piper failed: {e}")

    @staticmethod
    def _write_wav(path: Path, samples, sr: int) -> None:
        import wave
        import array
        vals = array.array("h")
        peak = max((abs(float(s)) for s in samples), default=1.0) or 1.0
        for s in samples:
            v = int(max(-1.0, min(1.0, float(s) / peak * 0.95)) * 32767)
            vals.append(v)
        with wave.open(str(path), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(int(sr))
            w.writeframes(vals.tobytes())

    # -- the contract ----------------------------------------------------------
    def render(self, text: str) -> Rendered:
        self.n += 1
        stem = self.out / f"{self.n:04d}_{self.backend}"
        r: Optional[Rendered] = None
        if self.backend == "kokoro":
            r = self._render_kokoro(text, stem)
        elif self.backend == "piper":
            r = self._render_piper(text, stem)
        if r is None or r.kind == "text":
            p = stem.with_suffix(".txt")
            p.write_text(text, encoding="utf-8")
            return r or Rendered(p, "text", "text")
        if self.play:
            play_file(r.path)
        return r


def finalists_report() -> str:
    lines = ["Ø2-02's voice - where it stands:", ""]
    lines.append(f"  active backend : {Voice().status()}")
    lines.append("")
    lines.append("  Kokoro British male voices (2026-08-21, measured F0):")
    for v, f0, note in (("bm_fable", 144.6, "high-male, protocol-droid band"),
                        ("bm_george", 143.7, "high-male, protocol-droid band"),
                        ("bm_daniel", 123.7, "mid"),
                        ("bm_lewis", 99.6, "deep")):
        lines.append(f"    {v:<10} {f0:6.1f} Hz   {note}")
    lines.append("")
    lines.append("  April Piper finalists (superseded, kept for reference):")
    for spk, path in FINALISTS.items():
        lines.append(f"    speaker {spk:<3} {'present' if path.exists() else 'MISSING':<8} {path.name}")
    lines += ["", "  Set one:  set O2_KOKORO_VOICE=bm_george"]
    return "\n".join(lines)
