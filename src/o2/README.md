# `o2` — the stub body (Track A)

Ø2-02's whole stack, running on the PC, **with the dog switched off**.

The real dog is expensive and far away, so nothing reaches him until it has already worked here.
That is what this package is for. Every rule that keeps the real dog safe is asserted here, where
breaking it costs nothing, so the first thing the real Ø2-02 ever runs is code that already worked.

## Run it

```
uv run python -m o2
```

or just double-click **`scripts\O2 Console.bat`** in the repo root. No dependencies — standard
library only, so there is nothing to install and nothing to break.

```
python -m o2                 # talk to him (needs OMEGA-ARC on 127.0.0.1:8001)
python -m o2 --offline       # no runtime needed; canned stand-in mind
python -m o2 --selftest      # the behaviour regression suite
python -m o2 --script o2/demo/first-light.txt
```

## What's here

| File | What it is |
|---|---|
| `body.py` | **The body contract** — five verbs (`speak/sound/posture/move/look`) + `park`. `StubBody` is a dog made of print statements. The BD-X implements this same interface later. |
| `mind.py` | **OMEGA-ARC client** — `POST /chat` against the real runtime, plus `LocalMind`, an offline stand-in so the loop stays testable with the runtime down. |
| `registry.py` | **The command registry** — `risk`/`gate`/`surfaces`, deliberately the same vocabulary as OMEGA-ARC's IX-D registry (ADR 0015) so these lift straight in. |
| `agent.py` | **The loop and the gates** — intent → mind → body, plus the `Watchdog`. |
| `console.py` | The text REPL. Every physical act prints as it happens. |
| `voice.py` | Piper, **rendered to files, never played out loud**. |
| `selftest.py` | 16 behaviour checks. Run before anything ships toward hardware. |

## The three rules it enforces

1. **The mind never gets locomotion for free.** It may `speak`, `sound`, and `look` on its own
   initiative — expression is free because nothing can be hurt by it. To *move* it must ask in
   words, and a human approves. (`MIND_MAY_SELF_INVOKE` in `registry.py`.)
2. **A moving body that loses its mind parks itself.** Stop, sit, `unsure.mp3`. The watchdog governs
   *motion*, not conversation — standing still while the mind thinks is fine, which is what the
   `processing.mp3` beep is for.
3. **No transport to the dog exists in this package.** Not disabled — absent. `selftest.py` asserts
   the source contains no dog address, no vendor SDK, no SSH, no flashing tool.

## Things running it actually taught us (2026-08-21)

- `execute()` took a parameter called `name`, and the `sound` command takes a kwarg called `name`.
  They collided. Fixed with a positional-only marker. **Found by the suite, not by the dog.**
- The runtime's full reasoning/planning/deliberation pipeline blew a 30-second budget on the first
  turn. The body talks in `mode="direct"` now — same voice model, no deliberation stages.
  `O2_MIND_MODE=runtime` gets the deliberating mind back when latency doesn't matter.
- The watchdog originally parked him whenever the mind was slow, which sat him down mid-sentence.
  A watchdog that fires while he is standing perfectly still is just a bug with a good name.

## Configuration

| Env var | Default | Meaning |
|---|---|---|
| `O2_MIND_URL` | `http://127.0.0.1:8001` | Where the mind lives. **A Jetson on his back changes this string and nothing else.** |
| `O2_MIND_MODE` | `direct` | `direct` (fast) or `runtime` (deliberating) |
| `O2_MIND_TIMEOUT` | `120` | Seconds; cold model loads are slow |
| `O2_MIND_ROOM` | `o2-02-body` | The embodiment memory room |
| `O2_SPEAKER` | `7` | Piper VCTK speaker — **decided 2026-08-21: speaker 7** |
| `O2_PIPER_EXE`, `O2_PIPER_MODEL` | auto | Piper isn't installed here yet; lines render as `.txt` until it is |

## What this is not

It is not a simulator. There is no physics, and Ø2-02 does not need one to get his mind built —
his body already walks. Physics is **Track B** (`unitree_mujoco` in WSL), and the reasons to
want it, and the one footgun that comes with it, are in the repo README.
