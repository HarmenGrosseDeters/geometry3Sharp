"""The built switch (#4466), from the rows of run-default.sh. Usage: evaluate_default.py <rows files or job logs>
Known models ("expected" rows): the same tets as in the last run. Fresh models: the default ("default") against the wrap alone ("wrap"), with the rules of evaluate.py; no gap is tolerated."""
import math
import re
import statistics
import sys

import evaluate as ev
import evaluate_switch as es

ev.ARMS = ("default", "wrap", "expected")
ARMS = ("default", "wrap")


def lines(paths):
    for path in paths:
        with open(path, errors="replace") as f:
            for line in f:
                yield re.sub(r"^\S+Z ", "", line).rstrip("\n")


def known(paths):
    want, got = {}, {}
    for line in lines(paths):
        p = [x.strip() for x in line.split(" | ")]
        if len(p) > 2 and p[1] == "expected":
            want[p[0]] = p[2].split()
        elif len(p) > 3 and p[1] == "default" and re.match(r"(NOT )?SOLVED", p[3]):
            b, t, w = re.search(r"bits ([0-9A-F]{12})", line), re.search(r"; tets (\d+)", line), "without a wrap" not in line
            got[p[0]] = (b[1] if b else "none", t[1] if t else "0", w, "refused:" in line)
    bad = []
    for i, (bits, tets) in want.items():
        g = got.get(i)
        # (what only the wrap gave: its tets, or refused as then)
        same = g is not None and (g[0] == bits and not g[2] if bits != "wrap" else g[2] and (g[3] if tets == "0" else g[1] == tets))
        if not same:
            bad.append((i, bits, tets, g))
    print(f"known models with an expected result: {len(want)}, {sum(b == 'wrap' for b, _ in want.values())} of them refused without a wrap; different: {len(bad)} {bad}")
    return set(want), bad


def main(paths):
    want, bad = known(paths)
    rows, _ = ev.read(paths)
    volume, only_one, peak, _ = es.more(paths)
    get = lambda i, a: rows.get((i, a), {})
    fresh = sorted({i for i, _ in rows} - want)
    closed = [i for i in fresh if get(i, "default").get("start", "").startswith("starts, closed")]
    unknown = [i for i in fresh if "start" not in get(i, "default")]
    gaps = [(i, a) for i in closed for a in ARMS if "time" not in get(i, a) and "exit" not in get(i, a)]
    print(f"{len(fresh)} fresh models, {len(closed)} closed, not known: {unknown}, gaps: {gaps}")
    if not closed:
        return bad
    right = lambda i, a: ev.right(dict(get(i, a), arm="library"))        # (the second check counts for both)
    wrong = lambda i, a: ev.success(get(i, a)) and not right(i, a)
    for a in ARMS:
        n = sum(right(i, a) for i in closed)
        lo, hi = ev.wilson(n, len(closed))
        v = [volume[i, a] for i in closed if right(i, a) and (i, a) in volume]
        t = [get(i, a).get("time", 900) for i in closed]
        print(f"{a}: right {n} = {100 * n / len(closed):.0f} % ({100 * lo:.0f} to {100 * hi:.0f}), wrong successes {[i for i in closed if wrong(i, a)]}, volume median {es.median(v):.2f} %, over 1 % {sum(x > 1 for x in v)}, "
              f"time median {statistics.median(t):.1f} s, sum {sum(t):.0f} s, above 120 s {sum(x > 120 for x in t)}, peak {max([peak.get((i, a), 0) for i in closed]):.0f} MB")
    print("right by the wrap only:", [i for i in closed if right(i, "wrap") and not right(i, "default")])
    print("right by the default only:", len([i for i in closed if right(i, "default") and not right(i, "wrap")]))
    d = es.paired([right(i, "default") for i in closed], [right(i, "wrap") for i in closed])
    print(f"difference {d[0]:+.1f} points ({d[1]:+.1f} to {d[2]:+.1f}); median factor of the times {es.median([get(i, 'default').get('time', 900) / max(get(i, 'wrap').get('time', 900), 0.05) for i in closed]):.2f}")
    # (an open input: both calls must give the same)
    pairs = [(i, get(i, "default").get("judge"), get(i, "wrap").get("judge")) for i in fresh if i not in closed]
    print("open models:", len(pairs), "different:", [i for i, a, b in pairs if a != b])
    return bad


if __name__ == "__main__":
    main(sys.argv[1:])
