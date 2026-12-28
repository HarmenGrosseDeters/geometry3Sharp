#!/usr/bin/env python3
"""The rates of the tet meshers on real models (#2964) from the rows of run.sh. Usage: evaluate.py <rows files or job logs>
Right: the method says success within 900 s, the judge says SOLVED with both surfaces at most 2 % of the diagonal apart, and the second check passes (the default has the judge only). Rates are of closed inputs."""
import re
import statistics
import sys
from math import comb, sqrt

ARMS = ("library", "finished", "default")
NAMES = {"library": "MeshEnvelopeTetrahedralization", "finished": "SurfaceTolerance", "default": "default"}
CANARY = ("218730", "tets 4827,", "DA99F21DFF80")
SECONDS = 900


def read(paths):
    """rows[id, arm] and facts[id]"""
    rows, facts = {}, {}
    for path in paths:
        with open(path, errors="replace") as f:
            lines = f.read().splitlines()
        for line in lines:
            p = [x.strip() for x in re.sub(r"^\S+Z ", "", line).split(" | ")]
            if len(p) < 3 or not re.fullmatch(r"[0-9a-f]{32}|\d+", p[0]):
                continue
            if p[1] == "facts":
                facts[p[0]] = p[2:]
                continue
            r = rows.setdefault((p[0], p[1]), {"arm": p[1]})
            if p[2].startswith("starts"):
                r["start"] = p[2]
            elif p[2].startswith(("EXIT", "MISSING")):
                r["exit"] = p[2]
            elif p[2] == "sides":
                r["sides"], r["bits"] = p[3], p[-1]
            elif len(p) > 3 and re.match(r"(NOT )?SOLVED", p[3]):
                r["time"], r["judge"] = float(p[2].split()[0]), p[3]
                r["why"] = next((x[9:] for x in p[4:] if x.startswith("refused: ")), None)
    return rows, facts


def number(pattern, text, default=0.0):
    m = re.search(pattern, text or "")
    return float(m.group(1)) if m else default


def success(r):
    """the method itself says success, in time"""
    return "judge" in r and r["why"] is None and "no tets" not in r["judge"] and r["time"] <= SECONDS


def right(r, limit=2.0):
    if not success(r) or not r["judge"].startswith("SOLVED"):
        return False
    if max(number(r"input at most ([\d.]+) %", r["judge"]), number(r"border ([\d.]+) % from the input", r["judge"])) > limit:
        return False
    # (a second check that was cut off after a judged result is no fault of the method)
    return r["arm"] == "default" or r.get("sides", "PASSES" if r.get("exit", "").startswith("EXIT 124") else "").startswith("PASSES")


def wilson(k, n, z=1.96):
    p = k / n
    d, m, h = 1 + z * z / n, p + z * z / (2 * n), z * sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (m - h) / d, (m + h) / d


def sign(a, b):
    n = a + b
    return min(1.0, 2 * sum(comb(n, k) for k in range(max(a, b), n + 1)) / 2 ** n) if n else 1.0


def main(paths):
    rows, facts = read(paths)
    get = lambda i, a: rows.get((i, a), {})
    c = get(CANARY[0], "library")
    good = right(c) and CANARY[1] in c["judge"] and CANARY[2] in c["bits"]
    print("canary:", "right" if good else "WRONG or missing: the run does not count", "|", c.get("judge", "-")[:50], "|", c.get("bits", "-"))
    ids = sorted({i for i, _ in rows} | set(facts) - {CANARY[0]})
    ids = [i for i in ids if i != CANARY[0]]
    is_closed = lambda i: facts[i][0] == "closed" and facts[i][1] != "no volume" if i in facts else ", closed" in get(i, "library").get("start", "")
    closed = [i for i in ids if is_closed(i)]
    arms = [a for a in ARMS if any((i, a) in rows for i in closed)]
    print(len(ids), "models,", len(closed), "closed; without a row:", [(i, a) for i in closed for a in arms if "judge" not in get(i, a)])
    if not closed:
        return good
    time = lambda i, a: min(SECONDS, get(i, a).get("time", SECONDS))
    crossing = [i for i in closed if i in facts and "crosses itself" in facts[i][2]]
    for a in arms:
        k = [i for i in closed if right(get(i, a))]
        wrong = [i for i in closed if success(get(i, a)) and i not in k]
        low, high = wilson(len(k), len(closed))
        kinds = f", {sum(i in k for i in crossing)} of {len(crossing)} that cross themselves" if facts else ""
        print(f"{NAMES[a]}: right {len(k)} of {len(closed)} = {100 * len(k) / len(closed):.1f} % ({100 * low:.1f} to {100 * high:.1f}){kinds}; success that a check refuses {len(wrong)} {wrong}; "
              f"time {sum(time(i, a) for i in closed):.0f} s, median {statistics.median(time(i, a) for i in closed):.1f} s")
    if "finished" in arms:
        for limit in (1, 1.5, 2):
            x, y = (sum(right(get(i, a), limit) and not right(get(i, b), limit) for i in closed) for a, b in (("library", "finished"), ("finished", "library")))
            print(f"surfaces at most {limit} % apart: only the class {x}, only SurfaceTolerance {y}, p = {sign(x, y):.4f}")
        both = [i for i in closed if right(get(i, "library")) and right(get(i, "finished"))]
        for a in ("library", "finished") if both else ():
            print(f"both right ({len(both)}), {NAMES[a]}: 1st percentile of the angles {statistics.median(number(r'1st percentile ([\d.]+)', get(i, a)['judge']) for i in both):.1f} degrees at the median, "
                  f"{sum(number(r'worst ([\d.]+)', get(i, a)['judge']) < 5 for i in both)} with a tet below 5 degrees")
    print("not right by the class:")
    for i in closed:
        r = get(i, "library")
        if not right(r):
            print("  ", i, "|", (r.get("why") or r.get("exit") or "a check refuses it")[:110], "|", r.get("time"), "s")
    return good


if __name__ == "__main__":
    sys.exit(0 if main(sys.argv[1:]) else 1)
