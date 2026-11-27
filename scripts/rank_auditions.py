"""Rank the 80 VCTK auditions against a C-3PO acoustic profile.

Bill, 2026-08-21: *"unless you can find a closer match to a C-3PO voice"*.

I cannot hear these files. What I can do is measure them and cut 80 candidates down to a
handful worth his ears. Every audition says the identical test sentence, which makes the
comparison unusually clean - duration alone is a direct read on speaking rate.

The C-3PO profile (Anthony Daniels' performance), as measurable quantities:

  * HIGH F0 FOR A MALE. Daniels pitches Threepio up; the fussy quality lives there.
    Target ~150-200 Hz median, against a typical male 100-130.
  * REEDY / NASAL, not chesty. Nasal resonance moves energy up and flattens the spectral
    tilt, so a high spectral centroid and a shallow tilt both point the right way.
  * BRISK AND PRECISE. Not a drawl. Same sentence everywhere, so shorter = brisker.
  * EXPRESSIVE, NOT FLAT. Threepio is anxious and animated; F0 should move.

Stdlib + numpy only.

    uv run --with numpy python rank_auditions.py
"""
from __future__ import annotations

import wave
from pathlib import Path

import numpy as np

SRC = Path(r"D:\downloads")
PATTERN = "test_vctk_*.wav"

# Target windows. Score is distance from the ideal, per feature, normalised.
F0_IDEAL = 175.0      # Hz, median
F0_RANGE = (140.0, 215.0)
CENTROID_IDEAL = 2100.0
RATE_IDEAL = 4.6      # seconds for the test sentence; brisk but not rushed


def read_wav(path: Path):
    with wave.open(str(path), "rb") as w:
        sr = w.getframerate()
        n = w.getnframes()
        raw = w.readframes(n)
        width = w.getsampwidth()
        ch = w.getnchannels()
    dtype = {1: np.uint8, 2: np.int16, 4: np.int32}[width]
    x = np.frombuffer(raw, dtype=dtype).astype(np.float64)
    if width == 1:
        x = (x - 128.0) / 128.0
    else:
        x /= float(np.iinfo(dtype).max)
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, sr


def f0_track(x, sr, fmin=70.0, fmax=350.0, frame=0.040, hop=0.010):
    """Autocorrelation pitch track over voiced frames."""
    N, H = int(frame * sr), int(hop * sr)
    lo, hi = int(sr / fmax), int(sr / fmin)
    out = []
    energy = []
    for s in range(0, len(x) - N, H):
        seg = x[s:s + N]
        e = float(np.sqrt(np.mean(seg ** 2)))
        energy.append(e)
        if e < 1e-3:
            out.append(0.0)
            continue
        seg = seg - seg.mean()
        ac = np.correlate(seg, seg, mode="full")[N - 1:]
        if ac[0] <= 0:
            out.append(0.0)
            continue
        ac = ac / ac[0]
        band = ac[lo:hi]
        if band.size == 0:
            out.append(0.0)
            continue
        k = int(np.argmax(band)) + lo
        # voiced only if the peak is a real periodicity, not noise
        out.append(sr / k if ac[k] > 0.35 else 0.0)
    return np.array(out), np.array(energy)


def spectral(x, sr):
    """Centroid (brightness) and tilt (chestiness) over the voiced portion."""
    N = 2048
    hop = 512
    cents, tilts = [], []
    freqs = np.fft.rfftfreq(N, 1 / sr)
    win = np.hanning(N)
    for s in range(0, len(x) - N, hop):
        seg = x[s:s + N]
        if np.sqrt(np.mean(seg ** 2)) < 1e-3:
            continue
        mag = np.abs(np.fft.rfft(seg * win)) + 1e-12
        cents.append(float(np.sum(freqs * mag) / np.sum(mag)))
        band = (freqs > 80) & (freqs < 5000)
        # dB-per-octave slope: steeply negative = chesty, shallow = reedy/nasal
        lf = np.log2(freqs[band] + 1e-9)
        db = 20 * np.log10(mag[band])
        tilts.append(float(np.polyfit(lf, db, 1)[0]))
    return float(np.median(cents)), float(np.median(tilts))


def formants(x, sr, order=None, frame=0.040, hop=0.020):
    """LPC formant estimate. This is the feature that stops the ranking handing back a
    list of women: a high F0 alone cannot tell "male voice pitched up" (Threepio) from
    "female voice" (not Threepio). Formants track vocal-tract LENGTH, which does.

    Male F3 sits near 2400-2600 Hz; female F3 near 2900-3200. Daniels keeps a male tract
    and lifts the pitch - so the signature we want is HIGH F0 with LOW formants.
    """
    if order is None:
        order = int(2 + sr / 1000)
    N, H = int(frame * sr), int(hop * sr)
    pre = np.append(x[0], x[1:] - 0.97 * x[:-1])       # pre-emphasis
    win = np.hamming(N)
    f3s, f1s = [], []
    for s in range(0, len(pre) - N, H):
        seg = pre[s:s + N]
        if np.sqrt(np.mean(seg ** 2)) < 2e-3:
            continue
        seg = seg * win
        r = np.correlate(seg, seg, mode="full")[N - 1:N + order]
        if r[0] <= 0:
            continue
        # Levinson-Durbin
        a = np.zeros(order + 1); a[0] = 1.0; e = r[0]
        try:
            for i in range(1, order + 1):
                acc = r[i] + np.dot(a[1:i], r[i - 1:0:-1]) if i > 1 else r[i]
                k = -acc / e
                a[1:i + 1] = a[1:i + 1] + k * a[i - 1::-1][:i]
                e *= (1 - k * k)
                if e <= 0:
                    raise ArithmeticError
        except (ArithmeticError, ValueError, IndexError):
            continue
        roots = np.roots(a)
        roots = roots[np.imag(roots) > 0.01]
        if roots.size < 3:
            continue
        f = np.sort(np.abs(np.angle(roots)) * sr / (2 * np.pi))
        bw_ok = f[(f > 200) & (f < 5000)]
        if bw_ok.size >= 3:
            f1s.append(bw_ok[0]); f3s.append(bw_ok[2])
    if len(f3s) < 8:
        return None, None
    return float(np.median(f1s)), float(np.median(f3s))


def analyse(path: Path):
    x, sr = read_wav(path)
    f0, energy = f0_track(x, sr)
    voiced = f0[f0 > 0]
    if voiced.size < 10:
        return None
    # trim leading/trailing silence for an honest speaking rate
    loud = np.where(energy > max(1e-3, 0.1 * energy.max()))[0]
    speech_s = (loud[-1] - loud[0]) * 0.010 if loud.size > 1 else len(x) / sr
    centroid, tilt = spectral(x, sr)
    f1, f3 = formants(x, sr)
    return {
        "f1": f1 or 0.0,
        "f3": f3 or 0.0,
        "f0": float(np.median(voiced)),
        "f0_std": float(np.std(voiced)),
        "centroid": centroid,
        "tilt": tilt,
        "speech_s": float(speech_s),
        "voiced_frac": float(voiced.size / max(1, f0.size)),
    }


def score(m):
    """Distance from the C-3PO profile. Lower is closer. F0 dominates - it is the
    feature that actually separates Threepio from a generic British man."""
    if not (F0_RANGE[0] <= m["f0"] <= F0_RANGE[1]):
        pitch = 2.0 + abs(m["f0"] - F0_IDEAL) / 60.0      # heavy penalty, still ranked
    else:
        pitch = abs(m["f0"] - F0_IDEAL) / 45.0
    bright = abs(m["centroid"] - CENTROID_IDEAL) / 900.0
    reedy = max(0.0, (-m["tilt"] - 7.0)) / 4.0            # steeper than -7 dB/oct = chesty
    rate = abs(m["speech_s"] - RATE_IDEAL) / 1.6
    flat = max(0.0, (22.0 - m["f0_std"])) / 18.0          # too monotone for Threepio
    # Male tract, lifted pitch. F3 above ~2800 Hz means a short (female) tract - penalise
    # hard, because that is a different voice, not a closer Threepio.
    f3 = m.get("f3") or 0.0
    tract = 0.0 if f3 <= 0 else max(0.0, (f3 - 2650.0)) / 260.0
    return 2.4 * pitch + 2.0 * tract + 0.9 * bright + 0.9 * reedy + 0.6 * rate + 0.5 * flat


def main() -> int:
    files = sorted(SRC.glob(PATTERN), key=lambda p: int(p.stem.split("_")[-1]))
    if not files:
        print(f"No auditions found at {SRC / PATTERN}")
        return 1
    rows = []
    for f in files:
        try:
            m = analyse(f)
        except Exception as e:
            print(f"  ! {f.name}: {type(e).__name__}: {e}")
            continue
        if m is None:
            continue
        m["speaker"] = int(f.stem.split("_")[-1])
        m["score"] = score(m)
        rows.append(m)
    rows.sort(key=lambda r: r["score"])

    print()
    print("  C-3PO-likeness ranking of the 80 VCTK auditions")
    print("  (measured, not heard - the last call is Bill's ears)")
    print()
    print("   rank  spk    F0     dF0      F1     F3   tilt   secs   score")
    print("   " + "-" * 64)
    for i, r in enumerate(rows[:12], 1):
        print(f"   {i:>4}  {r['speaker']:>3}  {r['f0']:6.1f}  {r['f0_std']:5.1f}  "
              f"{r['f1']:6.0f} {r['f3']:6.0f}  {r['tilt']:6.2f}  {r['speech_s']:5.2f}   {r['score']:.2f}")
    print("   " + "-" * 64)
    chosen = {7: "the April pick", 71: "the other finalist"}
    for spk, why in chosen.items():
        for i, r in enumerate(rows, 1):
            if r["speaker"] == spk:
                print(f"   for reference: speaker {spk:>2} ({why}) ranks {i}/{len(rows)}  "
                      f"F0 {r['f0']:.0f} Hz, score {r['score']:.2f}")
    print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
