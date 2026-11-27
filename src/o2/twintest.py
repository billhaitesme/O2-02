"""Smoke-test every TwinBody verb against real physics.

`--selftest` asserts the SAFETY rules and runs entirely on StubBody, which is why it happily
reported 19/19 while the twin could not execute a single navigation verb: a `_sim()` unpack was
one tuple short and `go_to`/`patrol` raised "too many values to unpack" the moment Bill asked
for either. Gates are not the only thing that can break; the body can too.

Needs mujoco, so it is NOT part of --selftest (which must stay stdlib-only):

    uv run --with "mujoco<3.12" --with numpy python -m o2 --twintest
"""
from __future__ import annotations


def run(world: str = "crate") -> int:
    from .console import build_world
    from .twinbody import TwinBody

    body = TwinBody(view=False, world=build_world(world))
    body.start(60)
    checks = [
        ("sit",        lambda: body.posture("sit")),
        ("lie",        lambda: body.posture("lie")),
        ("stretch",    lambda: body.posture("stretch")),
        ("stand",      lambda: body.posture("stand")),
        ("look",       lambda: body.look(30.0, 0.0)),
        ("sound",      lambda: body.sound("proud")),
        ("move",       lambda: body.move(0.3, 0.0, 0.0, 2.0)),
        ("turn_by",    lambda: body.turn_by(90.0)),
        ("go_to",      lambda: body.go_to(1.0, 0.0, seconds=25.0)),
        ("patrol",     lambda: body.patrol([(1.5, 0.0), (0.0, 0.0)], loops=1, seconds=60.0)),
        ("follow",     lambda: body.follow(speed=0.25, seconds=20.0)),
        ("stop",       lambda: body.stop("twintest")),
    ]
    print(f"\n  twin verb smoke test   world={world}")
    print("  " + "-" * 58)
    bad = 0
    for name, call in checks:
        n = len(body.events)
        try:
            call()
            body.wait(300)
        except Exception as e:                      # noqa: BLE001 - reporting is the point
            print(f"    FAIL  {name:<10} {type(e).__name__}: {e}")
            bad += 1
            continue
        refused = [e for e in body.events[n:] if e.verb == "refused"]
        if refused:
            print(f"    FAIL  {name:<10} refused: {refused[0].detail}")
            bad += 1
        else:
            print(f"    ok    {name}")
    body.close()
    print("  " + "-" * 58)
    print(f"  {len(checks) - bad}/{len(checks)} twin verbs work\n")
    return 0 if bad == 0 else 1
