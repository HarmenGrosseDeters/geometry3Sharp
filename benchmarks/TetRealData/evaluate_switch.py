#!/usr/bin/env python3
"""May the mesher without a wrap become the default (#4466)? The registered bars, from the rows of run-switch.sh. Usage: evaluate_switch.py <rows files or job logs>
S1: the class, today's default where it refuses. S2: the default also where the class lost or added parts or hollow spaces below 1 % of the diagonal. Right: success within 900 s, the judge and the second check agree."""
import math
import re
import statistics
import sys

import evaluate as ev

ev.ARMS = ("library", "default", "ftetwild")
NAMES = {"library": "class", "default": "default", "ftetwild": "fTetWild", "S1": "S1", "S2": "S2"}
median = lambda x: statistics.median(x) if x else math.nan


def more(paths):
    """per model and arm: difference of the volumes, what only one of them fills (both in % of the input), peak memory; and whether the class lost small parts"""
    volume, only_one, peak, small = {}, {}, {}, {}
    for path in paths:
        with open(path, errors="replace") as f:
            for line in f:
                p = [x.strip() for x in re.sub(r"^\S+Z ", "", line).split(" | ")]
                if len(p) < 4:
                    continue
                if p[2] == "more":
                    m = re.search(r"volumes (-?[\d.]+) difference, ([\d.]+) outside, ([\d.]+) missing", p[3])
                    if m:
                        volume[p[0], p[1]] = abs(float(m[1]))
                        only_one[p[0], p[1]] = float(m[2]) + float(m[3])
                    peak[p[0], p[1]] = float(re.search(r"peak (\d+) MB", p[3])[1])
                m = re.search(r"small_parts_input (\d+), small_parts (\d+), small_hollows_input (\d+), small_hollows (\d+)", line)
                if m and p[1] == "library":
                    small[p[0]] = m[1] != m[2] or m[3] != m[4]
                    flag = re.search(r"small parts kept (\w+)", line)
                    if flag and flag[1] != ("no" if small[p[0]] else "yes"):
                        print("the flag SmallPartsKept contradicts the counts:", p[0], flag[1])
    return volume, only_one, peak, small


def shaped(r):
    """right but for the two rules on the angles"""
    why = r.get("judge", "").split("% from the input; ")
    return ev.success(r) and len(why) == 2 and set(why[1].split(", ")) <= {"1st percentile of the angles below 5", "tet below 1 degree"} and ev.judged_right(dict(r, judge="SOLVED" + why[0] + "% from the input")) and r.get("sides", "").startswith("PASSES")


def paired(a, b, z=1.96):
    """difference of two paired shares with its 95 % interval, in points"""
    n = len(a)
    x, y = sum(p and not q for p, q in zip(a, b)), sum(q and not p for p, q in zip(a, b))
    d, s = (x - y) / n, math.sqrt(max(x + y - (x - y) ** 2 / n, 0.5)) / n
    return 100 * d, 100 * (d - z * s), 100 * (d + z * s)


def main(paths):
    rows, _ = ev.read(paths)
    volume, only_one, peak, small = more(paths)
    get = lambda i, a: rows.get((i, a), {})
    own = lambda i, a: ev.success(get(i, a))
    ids = sorted({i for i, _ in rows})
    c = get(ev.CANARY[0], "library")
    good = ev.judged_right(c) and ev.CANARY[1] in c["judge"] and ev.CANARY[2] in c.get("bits", "")
    print("canary:", "right" if good else "WRONG or missing: the run does not count")
    ids = [i for i in ids if i != ev.CANARY[0]]
    state = {i: ev.state(i, rows, {}) for i in ids}
    closed = [i for i in ids if state[i] == "closed"]
    print(f"{len(ids)} models, {len(closed)} closed, {sum(s == 'open' for s in state.values())} open, not known: {[i for i in ids if not state[i]]}")
    if not closed:
        return good
    # which method's result a caller gets
    used = {"S1": {i: "library" if own(i, "library") else "default" for i in closed}}
    used["S2"] = {i: "library" if own(i, "library") and not small.get(i, False) else "default" for i in closed}
    pick = lambda i, a: used[a][i] if a in used else a
    is_right = lambda i, a: ev.judged_right(get(i, pick(i, a))) and get(i, pick(i, a)).get("sides", "").startswith("PASSES")
    wrong = lambda i, a: own(i, pick(i, a)) and not is_right(i, a)
    one = lambda i, a: min(ev.SECONDS, get(i, a).get("time", ev.SECONDS))
    seconds = lambda i, a: one(i, a) if a not in used else one(i, "library") + (one(i, "default") if used[a][i] == "default" else 0)
    memory = lambda i, a: peak.get((i, a), math.nan) if a not in used else max(peak.get((i, x), 0) for x in ("library", used[a][i]))
    value = lambda pattern: lambda i, a: ev.number(pattern, get(i, pick(i, a)).get("judge"), math.nan)
    far = lambda i, a: max(value(r"input at most ([\d.]+) %")(i, a), value(r"border ([\d.]+) % from the input")(i, a))
    print(f"small parts or hollow spaces lost or added by the class (SmallPartsKept false): {sum(small.get(i, False) for i in closed)} of {sum(own(i, 'library') for i in closed)} successes")
    arms = [a for a in ("S1", "S2", "library", "default", "ftetwild") if a in used or any((i, a) in rows for i in closed)]
    print("| | " + " | ".join(NAMES[a] for a in arms) + " |\n|---|" + "---|" * len(arms))

    def line(text, f):
        print(f"| {text} | " + " | ".join(f(a) for a in arms) + " |")
    k = {a: [i for i in closed if is_right(i, a)] for a in arms}
    line("right", lambda a: "%d = %.0f %% (%.0f to %.0f)" % (len(k[a]), 100 * len(k[a]) / len(closed), *(100 * x for x in ev.wilson(len(k[a]), len(closed)))))
    line("right without the angle rules", lambda a: str(sum(is_right(i, a) or shaped(get(i, pick(i, a))) for i in closed)))
    line("passes the second check, whatever the judge says", lambda a: str(sum(own(i, pick(i, a)) and get(i, pick(i, a)).get("sides", "").startswith("PASSES") for i in closed)))
    line("success that a check refuses", lambda a: str(sum(wrong(i, a) for i in closed)))
    line("says itself that it failed", lambda a: str(sum(not own(i, pick(i, a)) for i in closed)))
    line("volumes differ by more than 1 %, of the right ones", lambda a: f"{sum(volume.get((i, pick(i, a)), math.inf) > 1 for i in k[a])}, median {median([volume.get((i, pick(i, a)), math.inf) for i in k[a]]):.2f} %")
    line("more than 1 % filled by only one", lambda a: f"{sum(only_one.get((i, pick(i, a)), math.inf) > 1 for i in k[a])}, median {median([only_one.get((i, pick(i, a)), math.inf) for i in k[a]]):.2f} %")
    line("largest distance: median, 95 % below", lambda a: "%.2f, %.2f %%" % (median([far(i, a) for i in k[a]]), sorted(far(i, a) for i in k[a])[int(0.95 * (len(k[a]) - 1))]) if k[a] else "-")
    angle, tets = value(r"1st percentile ([\d.]+)"), value(r"tets (\d+)")
    line("1st percentile of the angles, median", lambda a: f"{median([angle(i, a) for i in k[a]]):.1f} degrees")
    line("tets, median", lambda a: f"{median([tets(i, a) for i in k[a]]):.0f}")
    line("seconds: median, sum, above 120 s", lambda a: f"{median([seconds(i, a) for i in closed]):.1f}, {sum(seconds(i, a) for i in closed):.0f}, {sum(seconds(i, a) > 120 for i in closed)}")
    line("peak memory: median, largest", lambda a: "%.0f, %.0f MB" % (median(m), max(m)) if (m := [x for i in closed if (x := memory(i, a)) == x]) else "-")

    # the registered bars, on the same models
    for s in ("S1", "S2"):
        both = [i for i in closed if is_right(i, s) and is_right(i, "default")]
        d = paired([is_right(i, s) for i in closed], [is_right(i, "default") for i in closed])
        lost = [i for i in closed if is_right(i, "default") and not is_right(i, s)]
        bad = {a: [i for i in closed if wrong(i, a)] for a in (s, "default")}
        v = lambda a: [volume.get((i, pick(i, a)), math.inf) for i in both]
        near = [volume.get((i, pick(i, s)), math.inf) <= 1 for i in k[s]]
        f = {a: sorted(far(i, a) for i in both) for a in (s, "default")}
        at = lambda x, q: x[int(q * (len(x) - 1))] if x else math.nan
        ratio = median([seconds(i, s) / max(one(i, "default"), 0.05) for i in closed])
        total = sum(seconds(i, s) for i in closed) / sum(one(i, "default") for i in closed)
        slow = sum(seconds(i, s) > 120 for i in closed)
        room = [memory(i, s) for i in closed]
        fold = median([memory(i, s) / peak[i, "default"] for i in closed if peak.get((i, "default"))])
        bars = [("1 more right", d[0] >= 5 and d[1] > 0, "%+.1f points (%+.1f to %+.1f)" % d),
                ("2 hardly one lost", len(lost) <= 0.02 * len(closed), f"{len(lost)} {lost}"),
                ("3 no more wrong successes", len(bad[s]) <= min(len(bad["default"]), 0.02 * len(closed)), f"{len(bad[s])} {bad[s]} against {len(bad['default'])} {bad['default']}"),
                ("4 volume", bool(near) and sum(near) >= 0.9 * len(near) and median(v(s)) < median(v("default")), f"{sum(near)} of {len(near)} at most 1 %; both right ({len(both)}): median {median(v(s)):.2f} against {median(v('default')):.2f} %"),
                ("5 distance", at(f[s], 0.5) <= at(f["default"], 0.5) and at(f[s], 0.95) <= at(f["default"], 0.95), f"median {at(f[s], 0.5):.2f} against {at(f['default'], 0.5):.2f} %, 95 % below {at(f[s], 0.95):.2f} against {at(f['default'], 0.95):.2f} %"),
                ("6 angles", median([angle(i, s) for i in both]) >= median([angle(i, "default") for i in both]), f"{median([angle(i, s) for i in both]):.1f} against {median([angle(i, 'default') for i in both]):.1f} degrees"),
                ("7 time", ratio <= 3 and total <= 4 and slow <= 0.05 * len(closed), f"median factor {ratio:.2f}, sum {total:.2f}, {slow} above 120 s"),
                ("8 memory", fold <= 2 and max(room) <= 8192, f"median factor {fold:.2f}, largest {max(room):.0f} MB")]
        print(f"\n{s}: today's default in {sum(u == 'default' for u in used[s].values())} of {len(closed)}")
        for name, holds, text in bars:
            print(f"  {'holds ' if holds else 'MISSED'} {name}: {text}")
    if "ftetwild" in arms:
        d = paired([is_right(i, "library") for i in closed], [is_right(i, "ftetwild") for i in closed], 1.645)
        both = [i for i in closed if is_right(i, "library") and is_right(i, "ftetwild")]
        over = [i for i in k["library"] if volume.get((i, "library"), math.inf) > 1]
        print(f"\nBar of #4466, class against fTetWild: {d[0]:+.1f} points, one-sided 95 % bound {d[1]:+.1f}; over 1 % volume difference {len(over)} {over}; tets where both are right ({len(both)}) {median([tets(i, 'library') for i in both]):.0f} against {median([tets(i, 'ftetwild') for i in both]):.0f}")
    print("\nnot right by the class:")
    for i in closed:
        if not is_right(i, "library"):
            r = get(i, "library")
            print("  ", i, "|", (r.get("why") or r.get("exit") or r.get("judge") or "no row")[:110], "|", r.get("time"), "s | default right:", is_right(i, "default"))
    return good


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    sys.exit(0 if main(sys.argv[1:]) else 1)
