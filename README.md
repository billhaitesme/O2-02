# Ø2-02

**Ø2-02** ("Oh-Two Oh-Two") is a Unitree Go2 given a droid identity: a voice, a wake word, a
vocabulary of droid sounds, and a persistent mind that lives outside the robot and drives it through
a small, strict body contract.

The mind is [OMEGA-ARC](https://github.com/billhaitesme/The-Turning), a local-first runtime with
long-term memory. This repo is everything between that mind and a robot body: the contract, the
safety gates, the voice, and a physics twin where behaviours are proven before hardware runs them.

> This is a cleaned public snapshot of a private working repo. Third-party print files, purchase
> photos and working notes are not included.

## What's here

| Path | What |
|---|---|
| [`src/o2/`](src/o2/) | The agent. `body.py` is the body contract, `mind.py` the OMEGA-ARC client, `registry.py` the command registry and gates, `agent.py` the loop and watchdog, `voice.py` the Piper voice. Standard library only. |
| [`sim/`](sim/) | The MuJoCo physics twin: gait, navigation, follow-me, obstacle avoidance and patrol, with a spectator window. |
| [`sim/bridge/`](sim/bridge/) | The `unitree_mujoco` bridge. It speaks the same DDS topics as the real robot, so code runs on the twin or the dog unchanged. The interfaces are Unitree's standard SDK ones, as exposed on an EDU. |
| [`docs/programming/wake-word/`](docs/programming/wake-word/) | The "Hey O-Two" wake word: openWakeWord training config, notebook and the trained `hey_oh_two.onnx`. |
| [`assets/`](assets/) | His sound vocabulary and the voice finalists. |
| [`docs/JETSON-BACKPACK-BOM.md`](docs/JETSON-BACKPACK-BOM.md), [`docs/BACKPACK-ENCLOSURE.md`](docs/BACKPACK-ENCLOSURE.md) | The next step: a sealed IP54 backpack carrying a Jetson Orin Nano Super, so the mind rides on the dog. |
| [`docs/FOLLOW-OPTIONS-2026-08-21.md`](docs/FOLLOW-OPTIONS-2026-08-21.md) | Research brief on the Go2's sensors and how a follow-me can find its person without the remote. |
| [`scripts/`](scripts/) | Double-click launchers and voice-audition tools. |

## The body contract

A body is anything that implements five verbs and one reflex:

`speak` · `sound` · `posture` · `move` · `look` · and `park`

`StubBody` is a dog made of print statements. `TwinBody` drives the physics twin. A real robot body
sits behind the same verbs, and nothing above the contract changes when the body does. That is the
point: the same mind can be given a different body.

## The rules

1. **The one rule: the agent package contains no transport to the real robot.** Not disabled,
   absent. The self-test asserts it. A real body is a separate, deliberate piece.
2. **The mind never gets locomotion for free.** It may speak, make sounds and look on its own
   initiative, because nothing can be hurt by expression. To move it must ask, and a human approves.
3. **A moving body that loses its mind parks itself.** Stop, sit, signal. The watchdog governs
   motion, not conversation.
4. **Some commands are refused outright.** Flashing firmware, factory resets and unattended updates
   are in the registry as forbidden, so the doctrine is executable.
5. **Sim first.** Every behaviour is developed and certified in the twin before hardware runs it.

## Run it

No robot needed.

```
cd src
uv run python -m o2 --offline     # talk to him with a canned stand-in mind
uv run python -m o2 --selftest    # the behaviour regression suite
uv run python -m o2               # the real mind (needs OMEGA-ARC on 127.0.0.1:8001)
```

The twin and its spectator window are described in [`sim/README.md`](sim/README.md).

## Status

- **Working today:** the agent, gates and watchdog against the stub body and the twin; the trained
  wake word; the voice; the twin's walking, navigation, follow, avoidance and patrol stages.
- **Next:** the Jetson backpack, so the language model, speech and vision run onboard and the
  network becomes a bonus rather than a lifeline. Then camera follow-me and face recognition on the
  real dog.

## Credits

The twin uses Unitree's Go2 model (BSD-3-Clause, see `sim/models/unitree_go2/LICENSE`) and the
`unitree_mujoco` bridge. The wake word is trained with openWakeWord; the voice is Piper.
