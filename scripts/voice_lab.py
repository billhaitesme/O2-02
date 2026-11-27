"""Pitch-shift a Piper audition toward C-3PO.

Bill, 2026-08-21, on the top-5 "C-3PO" candidates: *"most of those sound feminine."*

He is right and the search was wrong-headed. Threepio is not a voice TYPE you can find in a
corpus of 80 ordinary British speakers - it is Anthony Daniels performing a character in the
upper part of HIS OWN male range. So: start from a male voice with the right character (Bill
already picked speaker 7) and lift it.

Target: ~130-160 Hz. That is high-male - fussy and light - without crossing into the female
range that made the last shortlist a dead end. Speaker 7 sits at 105 Hz, so the interesting
ladder is roughly +3 to +8 semitones.

Method: OLA time-stretch by r, then resample by r. Duration is preserved, pitch AND formants
move together - which is what we want here, because a shorter apparent vocal tract reads as
"smaller, not-quite-human", exactly the droid direction.

    uv run --with numpy python voice_lab.py --speaker 7 --semitones 0 3 5 7

Stdlib + numpy.
"""
from __future__ import annotations

import argparse
import wave
from pathlib import Path

import numpy as np

SRC = Path(r"D:\downloads")
OUT = Path(__file__).resolve().parents[1] / "out" / "voice-lab"


def read_wav(path: Path):
    with wave.open(str(path), "rb") as w:
        sr, n, width, ch = w.getframerate(), w.getnframes(), w.getsampwidth(), w.getnchannels()
        raw = w.readframes(n)
    dtype = {1: np.uint8, 2: np.int16, 4: np.int32}[width]
    x = np.frombuffer(raw, dtype=dtype).astype(np.float64)
    x = (x - 128.0) / 128.0 if width == 1 else x / float(np.iinfo(dtype).max)
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, sr


def write_wav(path: Path, x, sr):
    path.parent.mkdir(parents=True, exist_ok=True)
    peak = np.max(np.abs(x)) or 1.0
    pcm = np.clip(x / peak * 0.95, -1, 1)
    pcm = (pcm * 32767).astype(np.int16)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(pcm.tobytes())


# ----------------------------------------------------------------- pitch shift
def ola_stretch(x, rate, sr, frame=0.040, overlap=4):
    """Overlap-add time stretch. rate > 1 makes it LONGER."""
    N = int(frame * sr)
    Ha = N // overlap                       # analysis hop
    Hs = int(round(Ha * rate))              # synthesis hop
    win = np.hanning(N)
    out = np.zeros(int(len(x) * rate) + N)
    norm = np.zeros_like(out)
    for i, s in enumerate(range(0, len(x) - N, Ha)):
        d = i * Hs
        if d + N > len(out):
            break
        out[d:d + N] += x[s:s + N] * win
        norm[d:d + N] += win
    return out / np.maximum(norm, 1e-6)


def resample(x, ratio):
    """Linear resample. ratio > 1 -> shorter and higher."""
    n = int(len(x) / ratio)
    idx = np.arange(n) * ratio
    lo = np.floor(idx).astype(int)
    hi = np.minimum(lo + 1, len(x) - 1)
    frac = idx - lo
    return x[lo] * (1 - frac) + x[hi] * frac


def pitch_shift(x, semitones, sr):
    """BROKEN - DO NOT USE. Kept only so the failure is on the record.

    Intended: OLA time-stretch by r, then resample by r -> duration preserved, pitch up.
    Actual, measured 2026-08-21 with a controlled sine test:

        source 110 Hz  ->  +3st  expect 130.8  measured 111.1   (length 1.017x)
        source 110 Hz  ->  +5st  expect 146.8  measured 111.1
        source 145 Hz  ->  +5st  expect 193.6  measured 131.1

    It preserves duration and does NOT move pitch. Every F0 number in the first ladder run
    was therefore meaningless, and the two 400 Hz readings were the estimator railing on
    OLA artefacts, not real pitch.

    Not fixed, because it turned out to be unnecessary: Kokoro's `bm_fable` (144.6 Hz) and
    `bm_george` (143.7 Hz) already sit in the high-male Threepio band with no DSP at all.
    If a lift is ever genuinely wanted, use a real phase vocoder or WSOLA - not this.
    """
    raise NotImplementedError("pitch_shift is broken - see docstring. Use --semitones 0.")
    if abs(semitones) < 1e-6:
        return x
    r = 2.0 ** (semitones / 12.0)
    return resample(ola_stretch(x, r, sr), r)


def median_f0(x, sr, fmin=60.0, fmax=400.0):
    N, H = int(0.040 * sr), int(0.010 * sr)
    lo, hi = int(sr / fmax), int(sr / fmin)
    vals = []
    for s in range(0, len(x) - N, H):
        seg = x[s:s + N]
        if np.sqrt(np.mean(seg ** 2)) < 1e-3:
            continue
        seg = seg - seg.mean()
        ac = np.correlate(seg, seg, mode="full")[N - 1:]
        if ac[0] <= 0:
            continue
        ac /= ac[0]
        band = ac[lo:hi]
        if band.size:
            k = int(np.argmax(band)) + lo
            if ac[k] > 0.35:
                vals.append(sr / k)
    return float(np.median(vals)) if vals else 0.0


TEST = "I am Oh-Two Oh-Two, your loyal robot companion. How may I assist you today?"
KOKORO_DIR = Path(__file__).resolve().parents[1] / "voice" / "kokoro"
BRITISH_MALE = ("bm_daniel", "bm_fable", "bm_george", "bm_lewis")


def kokoro_render(voice, text=TEST, speed=1.0):
    from kokoro_onnx import Kokoro
    k = Kokoro(str(KOKORO_DIR / "kokoro-v1.0.onnx"), str(KOKORO_DIR / "voices-v1.0.bin"))
    samples, sr = k.create(text, voice=voice, speed=speed, lang="en-gb")
    return np.asarray(samples, dtype=np.float64), sr


def main() -> int:
    ap = argparse.ArgumentParser(description="Voice lab - render and lift toward Threepio")
    ap.add_argument("--kokoro", action="store_true", help="render the Kokoro British male voices")
    ap.add_argument("--voices", nargs="*", default=list(BRITISH_MALE))
    ap.add_argument("--speaker", type=int, help="instead: lift an April VCTK audition by number")
    ap.add_argument("--semitones", type=float, nargs="*", default=[0.0, 3.0, 5.0])
    ap.add_argument("--speed", type=float, default=1.0, help="Kokoro rate; Threepio is brisk")
    a = ap.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)
    jobs = []
    if a.speaker is not None:
        x, sr = read_wav(SRC / f"test_vctk_{a.speaker}.wav")
        jobs.append((f"vctk{a.speaker}", x, sr))
    if a.kokoro or a.speaker is None:
        for v in a.voices:
            x, sr = kokoro_render(v, speed=a.speed)
            jobs.append((v, x, sr))

    print()
    print("  voice lab - measured F0 after lift  (Threepio target ~130-160 Hz)")
    print("  " + "-" * 52)
    for name, x, sr in jobs:
        for st in a.semitones:
            y = pitch_shift(x, st, sr)
            tag = f"{name}_{'+' if st >= 0 else ''}{st:g}st".replace(".", "p")
            path = OUT / f"{tag}.wav"
            write_wav(path, y, sr)
            f0 = median_f0(y, sr)
            flag = "  <-- in range" if 128 <= f0 <= 162 else ""
            print(f"    {tag:<26} F0 {f0:6.1f} Hz   {path.name}{flag}")
    print("  " + "-" * 52)
    print(f"  written to {OUT}")
    print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
