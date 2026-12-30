#!/usr/bin/env python3
"""Verdict on a repair result from the separate shares of judge_open.h: right, wrong, or undecided because the file does not say what is solid (#3248).

  judge_open.py in.g3ar out.g3ar      prints the verdict, the reasons and the numbers

The limits are a first version, set on verdicts by eye; they are not tested yet on verdicts that were kept closed. Lengths are shares of the diagonal of the file's box.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
JUDGE = os.path.join(HERE, "bin", "Release", "judge_autorepair")
WRONG = (("lost_5_ext", 0.02, "a visible piece of the surface is lost"), ("lost_2", 0.05, "much of the surface is lost"))
UNDECIDED = (("part_2_ext", 0.02, "a part is swallowed or moved"), ("buried_5_ext", 0.05, "surface lies inside the result"), ("new_5_ext", 0.03, "new surface closes an opening"),
             ("new_2_ext", 0.03, "fine detail is covered"), ("hollowed", 0.05, "space inside a closed skin is empty"), ("filled", 0.03, "empty space is filled"),
             ("filled_unclear", 0.10, "space that the file leaves open to doubt is solid"))


def verdict(r):
    """(right | wrong | undecided, reasons)"""
    if not r or "error" in r:
        return "undecided", ["nothing to compare"]
    r = dict(r, filled=r["filled_open"] + r["filled_closed"])
    for name, rules in (("wrong", WRONG), ("undecided", UNDECIDED)):
        why = [text for key, limit, text in rules if r[key] > limit]
        if why:
            return name, why
    return "right", []


def measure(a, b, judge=JUDGE):
    return json.loads(subprocess.run([judge, "--open", a, b], capture_output=True, text=True, check=True).stdout)


if __name__ == "__main__":
    r = measure(*sys.argv[1:3])
    v, why = verdict(r)
    print(json.dumps({"verdict": v, "why": why, "numbers": r}))
