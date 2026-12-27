#!/usr/bin/env python3
"""The registered evaluation of the run `fourth` (#2964): 240 fresh models, the class of the library against SurfaceTolerance and the default.
Usage: evaluate_fourth.py <job logs or rows files>. Written before the run was started."""
import re
import statistics
import sys
from math import comb, sqrt

ARMS = ("library", "finished", "default")


def read(paths):
    rows = {}
    for path in paths:
        for line in open(path, errors="replace"):
            p = [x.strip() for x in re.sub(r"^\S+Z ", "", line.rstrip("\n")).split(" | ")]
            if len(p) < 3 or not p[0].isdigit():
                continue
            r = rows.setdefault((p[0], p[1]), {"arm": p[1]})
            if p[2].startswith("starts"):
                r["start"] = p[2]
            elif p[2].startswith("EXIT"):
                r["exit"] = p[2]
            elif p[2] == "sides":
                r["sides"] = p[3]
            elif len(p) > 3 and re.match(r"(NOT )?SOLVED", p[3]):
                r["time"], r["judge"] = float(p[2].split()[0]), p[3]
                r["why"] = next((x[9:] for x in p[4:] if x.startswith("refused: ")), None)
            elif p[2] == "MISSING":
                r["exit"] = "MISSING"
    return rows


def number(pattern, text, default=None):
    m = re.search(pattern, text or "")
    return float(m.group(1)) if m else default


def success(r):
    """the method itself says success, within 900 s"""
    return "judge" in r and r["why"] is None and "no tets" not in r["judge"] and r["time"] <= 900


def judge(r, limit=2.0):
    if not r["judge"].startswith("SOLVED"):
        return False
    return max(number(r"input at most ([\d.]+) %", r["judge"], 0), number(r"border ([\d.]+) % from the input", r["judge"], 0)) <= limit


def right(r, limit=2.0):
    """both checks; the default has only the judge ("-" in place of the second check)"""
    return success(r) and judge(r, limit) and r.get("sides", "-" if r.get("arm") == "default" else "").startswith(("PASSES", "-"))


def wilson(k, n, z=1.96):
    p = k / n
    d, m, h = 1 + z * z / n, p + z * z / (2 * n), z * sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (m - h) / d, (m + h) / d


def sign(a, b):
    n = a + b
    return min(1.0, 2 * sum(comb(n, k) for k in range(max(a, b), n + 1)) / 2 ** n) if n else 1.0


def main(paths):
    rows = read(paths)
    canary = {a: rows.get(("218730", a), {}).get("judge", "-")[:70] for a in ARMS}
    print("canary:", canary)
    ids = sorted({i for i, a in rows if i != "218730"}, key=int)
    start = lambda i: rows.get((i, "library"), {}).get("start", "")
    closed = [i for i in ids if ", closed" in start(i)]
    opened = [i for i in ids if ", open" in start(i)]
    get = lambda i, a: rows.get((i, a), {})
    print(len(ids), "models,", len(closed), "closed,", len(opened), "open; without a start:", [i for i in ids if i not in closed + opened])
    print("open inputs that the class does not refuse:", [i for i in opened if get(i, "library").get("why") is None])
    print("cut off or lost:", [(i, a, get(i, a).get("exit", "no row")) for i in closed for a in ARMS if "judge" not in get(i, a)])
    n = len(closed)
    for a in ARMS:
        s = [i for i in closed if success(get(i, a))]
        k = [i for i in s if right(get(i, a))]
        low, high = wilson(len(k), n)
        print(f"{a}: right {len(k)} of {n} = {100 * len(k) / n:.1f} % ({100 * low:.1f} to {100 * high:.1f}); judge alone {sum(judge(get(i, a)) for i in s)}; "
              f"refused {sum(1 for i in closed if get(i, a).get('why') is not None)}")
        print("  success that a check refuses:", [(i, get(i, a)["judge"][:60], get(i, a).get("sides", "no sides")[:90]) for i in s if i not in k])
    for limit in (1, 1.5, 2):
        one = [i for i in closed if right(get(i, "library"), limit) and not right(get(i, "finished"), limit)]
        two = [i for i in closed if right(get(i, "finished"), limit) and not right(get(i, "library"), limit)]
        print(f"limit {limit} %: only the class {len(one)}, only SurfaceTolerance {len(two)} {two}, p = {sign(len(one), len(two)):.4f}")
    both = [i for i in closed if right(get(i, "library")) and right(get(i, "finished"))]
    angle = lambda i, a: number(r"1st percentile ([\d.]+)", get(i, a)["judge"], 0)
    worst = lambda i, a: number(r"worst ([\d.]+)", get(i, a)["judge"], 0)
    for a in ("library", "finished") if both else ():
        print(f"{a}, both right ({len(both)}): median 1st percentile {statistics.median(angle(i, a) for i in both):.1f}, with a tet below 5 degrees {sum(worst(i, a) < 5 for i in both)}")
    timed = [i for i in closed if all("time" in get(i, a) or "exit" in get(i, a) for a in ARMS)]
    time = lambda i, a: min(900.0, get(i, a).get("time", 900.0))
    total = {a: sum(time(i, a) for i in timed) for a in ARMS}
    slow = max(timed, key=lambda i: time(i, "library"))
    print("time:", {a: round(t) for a, t in total.items()}, f"ratio {total['library'] / total['finished']:.2f}, without {slow} "
          f"{(total['library'] - time(slow, 'library')) / max(0.1, total['finished'] - time(slow, 'finished')):.2f}; median",
          {a: statistics.median(time(i, a) for i in timed) for a in ARMS}, "over 60 s", {a: sum(time(i, a) > 60 for i in timed) for a in ARMS})
    print("not right by the class:", [(i, (get(i, "library").get("why") or get(i, "library").get("exit") or "check")[:80], get(i, "library").get("time")) for i in closed if not right(get(i, "library"))])


if __name__ == "__main__":
    main(sys.argv[1:])
