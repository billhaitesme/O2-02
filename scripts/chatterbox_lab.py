"""Chatterbox: direct a performance instead of picking a voice.

Kokoro hands you 54 fixed voices. Chatterbox clones from a reference clip and gives you an
`exaggeration` knob - so it is the difference between choosing a voice and *directing* one.
For a character droid that is the interesting axis.

Runs on CPU ON PURPOSE. The 8 GB card is already holding OMEGA-ARC's 12B mind, and the
omega-arc notes carry a VRAM-contention crash on record (training v2). A slow audition beats
fighting Ollama for memory.

    uv run --with chatterbox-tts --with resemble-perth --with setuptools --with soundfile         python chatterbox_lab.py --ref REF.wav

The extra two flags are not optional and the failure they fix is opaque, so: chatterbox calls
`perth.PerthImplicitWatermarker()` to watermark its output. `perth/__init__.py` imports that
class behind a bare `except ImportError: PerthImplicitWatermarker = None`, so a missing
dependency does not surface as an import error - it surfaces later as

    TypeError: 'NoneType' object is not callable

The swallowed cause is `ModuleNotFoundError: No module named 'pkg_resources'`: perth still uses
the deprecated setuptools API that modern Python no longer ships. Hence `--with setuptools`.

On the reference clip: aim for the protocol-droid ARCHETYPE, not an impersonation of a
specific living performer. Ø2-02 authors his own identity - that was the whole point of the
body/mind split - so "fussy British protocol droid" fits and "sounds exactly like a particular
actor" does not.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "out" / "voice-lab"
TEST = "I am Oh-Two Oh-Two, your loyal robot companion. How may I assist you today?"


def main() -> int:
    ap = argparse.ArgumentParser(description="Chatterbox audition lab (CPU)")
    ap.add_argument("--ref", type=Path, required=True, help="reference clip to clone from")
    ap.add_argument("--text", default=TEST)
    ap.add_argument("--exaggeration", type=float, nargs="*", default=[0.4, 0.7, 1.0])
    ap.add_argument("--cfg", type=float, default=0.4, help="lower = follows the reference harder")
    ap.add_argument("--tag", default="cb")
    a = ap.parse_args()

    if not a.ref.exists():
        print(f"  reference not found: {a.ref}")
        return 1

    import torch
    from chatterbox.tts import ChatterboxTTS
    import soundfile as sf

    print(f"  torch {torch.__version__} | device cpu | ref {a.ref.name}")
    t0 = time.time()
    model = ChatterboxTTS.from_pretrained(device="cpu")
    print(f"  model loaded in {time.time() - t0:.0f}s")

    OUT.mkdir(parents=True, exist_ok=True)
    for ex in a.exaggeration:
        t1 = time.time()
        wav = model.generate(a.text, audio_prompt_path=str(a.ref),
                             exaggeration=ex, cfg_weight=a.cfg)
        arr = wav.squeeze(0).detach().cpu().numpy()
        path = OUT / f"{a.tag}_ex{str(ex).replace('.', 'p')}.wav"
        sf.write(str(path), arr, model.sr)
        print(f"    exaggeration {ex:>4}  ->  {path.name}   ({time.time() - t1:.0f}s)")
    print(f"  written to {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
