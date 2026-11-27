"""Delivery lab - tune the PERFORMANCE, not the voice identity.

Bill, 2026-08-21: *"i want one based on it. because their cadence, inflection, diction, and
delivery is what matters."*

So those are the knobs, as measurable quantities:

  cadence     speaking rate + how much of the line is pause
  inflection  pitch range across the line, in semitones
  diction     articulation crispness - driven by rate and by the punctuation of the text
  delivery    the combination, judged by ear

Lines are ORIGINAL, written in the register - not transcribed dialogue.

Rule of the house after 2026-08-21: the harness self-checks before its output is trusted.
`--selfcheck` asserts that asking for a faster rate actually produces a shorter file. The
pitch-shifter that shipped without that check did nothing at all, twice.

    uv run --with kokoro-onnx --with numpy python delivery_lab.py --selfcheck
    uv run --with kokoro-onnx --with numpy python delivery_lab.py --sweep
"""
from __future__ import annotations

import argparse
import wave
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
KOKORO_DIR = REPO / "voice" / "kokoro"
OUT = REPO / "out" / "delivery-lab"

LINES = {
    "fussy": ("Oh! I really must protest. The probability of success is approximately "
              "three percent. I do wish someone would listen to me."),
    "deadpan": ("That is a bad idea. There is a high probability that you will be injured. "
                "I will watch."),
    "id": "I am Oh-Two Oh-Two, your loyal robot companion. How may I assist you today?",
}


def write_wav(path: Path, samples, sr: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    x = np.asarray(samples, dtype=np.float64)
    peak = float(np.max(np.abs(x))) or 1.0
    pcm = (np.clip(x / peak * 0.95, -1, 1) * 32767).astype(np.int16)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(int(sr))
        w.writeframes(pcm.tobytes())


def measure(x, sr):
    """Rate, pause fraction, and pitch range - the three delivery numbers."""
    x = np.asarray(x, dtype=np.float64)
    N, H = int(0.040 * sr), int(0.010 * sr)
    f0s, loud = [], []
    # fmax 300 not 400: male speech does not exceed it, and a ceiling that speech can reach
    # is a ceiling frames will RAIL on. Measured 2026-08-21: at fmax 400, bm_fable put its
    # p75 AND p95 at exactly 400.0 - a quarter of frames pinned to the limit - which showed
    # up as a fake 27-semitone inflection range. Railed frames are now discarded outright.
    F_MIN, F_MAX = 65.0, 300.0
    lo, hi = int(sr / F_MAX), int(sr / F_MIN)
    for s in range(0, len(x) - N, H):
        seg = x[s:s + N]
        e = float(np.sqrt(np.mean(seg ** 2)))
        loud.append(e)
        if e < 2e-3:
            continue
        seg = seg - seg.mean()
        ac = np.correlate(seg, seg, mode="full")[N - 1:]
        if ac[0] <= 0:
            continue
        ac /= ac[0]
        band = ac[lo:hi]
        if band.size:
            k = int(np.argmax(band)) + lo
            f = sr / k
            railed = k <= lo + 1 or k >= hi - 1
            if ac[k] > 0.45 and not railed:
                f0s.append(f)
    loud = np.array(loud)
    thr = max(2e-3, 0.10 * loud.max()) if loud.size else 2e-3
    speech = loud > thr
    dur = len(x) / sr
    pause_frac = float(1.0 - speech.mean()) if speech.size else 0.0
    if len(f0s) > 8:
        f = np.array(f0s)
        p5, p95 = np.percentile(f, 5), np.percentile(f, 95)
        semis = float(12 * np.log2(p95 / max(p5, 1e-6)))
        med = float(np.median(f))
    else:
        semis, med = 0.0, 0.0
    return {"dur": dur, "pause": pause_frac, "range_st": semis, "f0": med}


_K = None


def kokoro(text, voice, speed):
    global _K
    if _K is None:
        from kokoro_onnx import Kokoro
        _K = Kokoro(str(KOKORO_DIR / "kokoro-v1.0.onnx"), str(KOKORO_DIR / "voices-v1.0.bin"))
    return _K.create(text, voice=voice, speed=speed, lang="en-gb")


def selfcheck() -> int:
    """Does the rate knob actually change the rate? Verify the harness before trusting it."""
    text = LINES["id"]
    print("\n  self-check: rate knob")
    rows = []
    for sp in (0.85, 1.0, 1.20):
        x, sr = kokoro(text, "bm_fable", sp)
        m = measure(x, sr)
        rows.append((sp, m["dur"], m["f0"]))
        print(f"    speed {sp:<5} duration {m['dur']:5.2f}s   F0 {m['f0']:6.1f} Hz")
    slow, mid, fast = (r[1] for r in rows)
    ok_dir = slow > mid > fast
    ratio = slow / fast
    ok_mag = 1.25 < ratio < 1.55                       # 0.85 -> 1.20 is a 1.41x span
    f0s = [r[2] for r in rows]
    ok_pitch = max(f0s) - min(f0s) < 12.0              # rate must not drag pitch around
    print(f"    monotonic: {ok_dir}   span {ratio:.2f}x (expect ~1.41): {ok_mag}   "
          f"pitch stable: {ok_pitch}")
    ok = ok_dir and ok_mag and ok_pitch
    print(f"  {'PASS - the knob does what it says' if ok else 'FAIL - do not trust this output'}\n")
    return 0 if ok else 1


def sweep(voices, speeds, lines) -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    print("\n  delivery sweep")
    print("   " + "-" * 72)
    print(f"   {'file':<34}{'dur':>6}{'pause%':>8}{'range(st)':>11}{'F0':>8}")
    print("   " + "-" * 72)
    for line_key in lines:
        for v in voices:
            for sp in speeds:
                x, sr = kokoro(LINES[line_key], v, sp)
                m = measure(x, sr)
                name = f"{line_key}_{v}_sp{str(sp).replace('.', 'p')}.wav"
                write_wav(OUT / name, x, sr)
                print(f"   {name:<34}{m['dur']:6.2f}{m['pause']*100:8.1f}"
                      f"{m['range_st']:11.1f}{m['f0']:8.1f}")
    print("   " + "-" * 72)
    print(f"   written to {OUT}\n")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Delivery lab - cadence/inflection/diction")
    ap.add_argument("--selfcheck", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--voices", nargs="*", default=["bm_fable", "bm_george"])
    ap.add_argument("--speeds", type=float, nargs="*", default=[0.9, 1.0, 1.15])
    ap.add_argument("--lines", nargs="*", default=["fussy", "deadpan"])
    a = ap.parse_args()
    if a.selfcheck or not a.sweep:
        rc = selfcheck()
        if rc or not a.sweep:
            return rc
    return sweep(a.voices, a.speeds, a.lines)


if __name__ == "__main__":
    raise SystemExit(main())
