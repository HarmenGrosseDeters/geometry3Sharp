#!/usr/bin/env python3
"""Second version of the check of a repair result (#3248): is the outside right, and did the inside change?

  judge_bounds.py in.g3ar out.g3ar      prints the answer, the reasons and the numbers

Answers: wrong, undecided, inside (the outside is right, the inside was filled or emptied; never counts as right), right. Sizes are shares of the diagonal of the object that a
place belongs to; a place lies farther than 0.5 % from the other surface. The limits come from the proposal of 30 December 2026 and were not fitted to the tests with a known answer.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
JUDGE = os.path.join(HERE, "bin", "Release", "judge_autorepair")
PLACE, LID, FRONT = 0.02, 0.03, 0.95
SOUND = ("out_boundary_edges", "out_nonmanifold_edges", "out_inconsistent_edges", "out_exact_si_pairs", "out_outer_inverted_components")


def verdict(r, faults=()):
    """(wrong | undecided | inside | right, reasons); r: numbers of --bounds, faults: names of SOUND fields that are not 0"""
    if faults:
        return "wrong", ["the result is no sound solid: " + ", ".join(faults)]
    if not r or "error" in r:
        return "undecided", ["nothing to compare"]
    turned = r["front"] < FRONT
    if r["lost"] >= PLACE:
        return "wrong", ["a visible place of the surface is lost"]
    if r["lid"] >= LID and not turned:
        return "wrong", ["new surface closes open space"]
    if max(r["unopened"], r["under"]) >= PLACE and not turned:
        return "wrong", ["new surface where the file has no opening"]
    why = [text for bad, text in ((r["added"] >= LID and turned, "new surface, and the file's directions cannot be trusted"), (r["buried"] >= PLACE, "surface lies inside the result"),
                                 (r.get("small", 0.0) >= PLACE, "a small part changed by more than 0.5 % of its own size")) if bad]
    if why:
        return "undecided", why
    why = [text for bad, text in ((r["filled"] >= PLACE, "empty space is filled"), (r["emptied"] >= PLACE, "solid space is empty"), (r["walls"] >= PLACE, "the wall of a hollow space is gone or new")) if bad]
    return ("inside", why) if why else ("right", [])


def measure(a, b, judge=JUDGE, sound=False):
    """numbers of --bounds, and with sound=True the faults of the result itself"""
    r = json.loads(subprocess.run([judge, "--bounds", a, b], capture_output=True, text=True, check=True).stdout)
    if not sound:
        return r, []
    q = json.loads(subprocess.run([judge, b, b], capture_output=True, text=True, check=True).stdout)
    return r, [k for k in SOUND if q.get(k)]


if __name__ == "__main__":
    numbers, bad = measure(*sys.argv[1:3], sound=True)
    v, reasons = verdict(numbers, bad)
    print(json.dumps({"verdict": v, "why": reasons, "numbers": numbers}))
