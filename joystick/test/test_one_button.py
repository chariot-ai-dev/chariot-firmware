#!/usr/bin/env python3
"""test_one_button.py FOLDER: one_button.txt through the cockpit's joystick.py, which lies in FOLDER."""
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
from joystick import Joystick  # noqa: E402

STATE = {"standing": "stands", "manual": "hand", "automatic": "self"}
DT, failed, cases, name = 0.01, 0, 0, None
for n, line in enumerate((Path(__file__).parent / "one_button.txt").read_text().splitlines(), 1):
    line = line.split("#")[0].strip()
    if line.startswith("case "):
        name, cases, j, t = line[5:], cases + 1, Joystick(), 0.0
        for _ in range(10):
            t += DT
            j.step(t, False, 0.0, 0.0)
    elif line:
        hand, want = line.split(":")
        seconds, flags, ahead, right = hand.split()
        want = want.split("!")[0].split()
        if "h" in flags:
            j.stopped()
        for _ in range(round(float(seconds) / DT)):
            t += DT
            out = j.step(t, "b" in flags, float(ahead), float(right), "no word" if "x" in flags else None)
        got = [STATE[out.mode]] + [float(v) for v in (out.forward, out.right)] * (out.mode == "manual")
        if got != want[:1] + [float(v) for v in want[1:]]:
            failed += 1
            print("FAIL line %d, %s: want %s, got %s" % (n, name, want, got))
print("one_button.txt: %d cases through joystick.py, %d lines failed" % (cases, failed))
sys.exit(failed > 0 or cases < 20)
