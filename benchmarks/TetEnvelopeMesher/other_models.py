#!/usr/bin/env python3
"""The random sample of an ABC chunk, and the registered evaluation of the runs on web models and CAD exports (#2964). Written before the runs were started.
  other_models.py select <listing of 7z l -slt> <out.txt> <count>     random files in random order (out.txt), and the same sorted for 7z (chosen.sorted)
  other_models.py evaluate <job logs or rows files>
Rows hold ids, counts and measures: no geometry."""
import os
import random
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate_fourth as ev      # noqa: E402  (the same definition of "right", the same interval and sign test)

SEED = 2026122704
BYTES = (10_000, 50_000_000)
CANARY = ("218730", 4827, "DA99F21DFF80")


def select(listing, out, count):
    files, path = [], None
    for line in open(listing, errors="replace"):
        key, _, value = line.strip().partition(" = ")
        if key == "Path":
            path = value
        elif key == "Size" and path and value.isdigit():
            if path.lower().endswith(".obj") and BYTES[0] <= int(value) <= BYTES[1] and re.fullmatch(r"[\w./-]+", path) and ".." not in path and path[0] != "/":
                files.append(path)
            path = None
    chosen = random.Random(SEED).sample(sorted(files), min(count, len(files)))
    with open(out, "w") as f:
        f.write("".join(p + "\n" for p in chosen))
    with open(os.path.join(os.path.dirname(out), "chosen.sorted"), "w") as f:
        f.write("".join(p + "\n" for p in sorted(chosen)))
    print(f"{len(files)} files in the size range, {len(chosen)} chosen")


def read(paths):
    rows, facts, bits = {}, {}, {}
    for path in paths:
        for line in open(path, errors="replace"):
            p = [x.strip() for x in re.sub(r"^\S+Z ", "", line.rstrip("\n")).split(" | ")]
            if len(p) < 3 or not re.fullmatch(r"[0-9a-f]{32}|\d+", p[0]):
                continue
            if p[1] == "facts":
                facts[p[0]] = p[2:]
                continue
            r = rows.setdefault((p[0], p[1]), {"arm": p[1]})
            if p[2].startswith("starts"):
                r["start"] = p[2]
            elif p[2].startswith("EXIT"):
                r["exit"] = p[2]
            elif p[2] == "sides":
                r["sides"] = p[3]
                bits[p[0], p[1]] = p[-1]
            elif len(p) > 3 and re.match(r"(NOT )?SOLVED", p[3]):
                r["time"], r["judge"] = float(p[2].split()[0]), p[3]
                r["why"] = next((x[9:] for x in p[4:] if x.startswith("refused: ")), None)
    # the second check takes up to 14 minutes on 600,000 triangles: where it was cut off after the judge had finished, the judge alone decides, and the row is listed
    for r in rows.values():
        if "judge" in r and r.get("exit", "").startswith("EXIT 124") and "sides" not in r:
            r["sides"] = "- cut off"
    return rows, facts, bits


def evaluate(paths):
    rows, facts, bits = read(paths)
    get = lambda i, a: rows.get((i, a), {})
    c = get(CANARY[0], "library")
    good = f"tets {CANARY[1]}," in c.get("judge", "") and c["judge"].startswith("SOLVED") and CANARY[2] in bits.get((CANARY[0], "library"), "")
    print("canary:", "right" if good else "WRONG: the run does not count", c.get("judge", "-")[:60])
    ids = [i for i in facts if i != CANARY[0]]
    kinds = {}
    for i in ids:
        kinds.setdefault(facts[i][0] if facts[i][0] != "closed" else "closed, " + facts[i][1], []).append(i)
    print(len(ids), "files:", {k: len(v) for k, v in sorted(kinds.items())})
    # the same model twice (equal counts, volume and thickness) counts once
    seen, closed, twice = {}, [], []
    for i in ids:
        if facts[i][0] == "closed" and facts[i][1] != "no volume":
            key = facts[i][2]
            (twice if key in seen else closed).append(i)
            seen.setdefault(key, i)
    print("stored twice:", twice)
    print("second check cut off:", [k for k, r in rows.items() if r.get("sides") == "- cut off"])
    print("without a volume, called a success by:", [(i, a) for i in kinds.get("closed, no volume", []) for a in ev.ARMS if "time" in get(i, a) and get(i, a)["why"] is None])
    groups = {"all with a volume": closed, "that cross themselves": [i for i in closed if "crosses itself" in facts[i][2]], "without a crossing": [i for i in closed if "no crossing" in facts[i][2]],
              "sheets": [i for i in closed if facts[i][1] == "sheet"], "of one shell": [i for i in closed if "shells 1," in facts[i][2]]}
    for name, g in groups.items():
        print(f"\n{name}: {len(g)}")
        for a in ev.ARMS if g else ():
            s = [i for i in g if ev.success(get(i, a))]
            k = [i for i in s if ev.right(get(i, a))]
            low, high = ev.wilson(len(k), len(g))
            print(f"  {a}: right {len(k)} of {len(g)} = {100 * len(k) / len(g):.1f} % ({100 * low:.1f} to {100 * high:.1f}), refused {sum(get(i, a).get('why') is not None for i in g)}, "
                  f"cut off {sum('judge' not in get(i, a) for i in g)}, success that a check refuses {len(s) - len(k)}")
    print()
    for a in ev.ARMS:
        print(f"{a}, success that a check refuses:", [(i, get(i, a)["judge"][:150], get(i, a)["judge"].split("; ")[-1][:80], get(i, a).get("sides", "no sides")[:90]) for i in closed if ev.success(get(i, a)) and not ev.right(get(i, a))])
    for limit in (1, 1.5, 2):
        one = [i for i in closed if ev.right(get(i, "library"), limit) and not ev.right(get(i, "finished"), limit)]
        two = [i for i in closed if ev.right(get(i, "finished"), limit) and not ev.right(get(i, "library"), limit)]
        print(f"limit {limit} %: only the class {len(one)}, only SurfaceTolerance {len(two)} {two}, p = {ev.sign(len(one), len(two)):.4f}")
    both = [i for i in closed if ev.right(get(i, "library")) and ev.right(get(i, "finished"))]
    for a in ("library", "finished") if both else ():
        print(f"{a}, both right ({len(both)}): median 1st percentile {statistics.median(ev.number(r'1st percentile ([\d.]+)', get(i, a)['judge'], 0) for i in both):.1f}, "
              f"with a tet below 5 degrees {sum(ev.number(r'worst ([\d.]+)', get(i, a)['judge'], 0) < 5 for i in both)}")
    if closed:
        time = lambda i, a: min(900.0, get(i, a).get("time", 900.0))
        total = {a: sum(time(i, a) for i in closed) for a in ev.ARMS}
        slow = max(closed, key=lambda i: time(i, "library"))
        print("time:", {a: round(t) for a, t in total.items()}, f"ratio {total['library'] / total['finished']:.2f}, without {slow} {(total['library'] - time(slow, 'library')) / max(0.1, total['finished'] - time(slow, 'finished')):.2f}; median",
              {a: statistics.median(time(i, a) for i in closed) for a in ev.ARMS}, "over 60 s", {a: sum(time(i, a) > 60 for i in closed) for a in ev.ARMS})
    print("not right by the class:")
    for i in closed:
        r = get(i, "library")
        if not ev.right(r):
            print("  ", i, "|", (r.get("why") or r.get("exit") or "a check refuses it")[:110], "|", r.get("time"), "|", facts[i][1], facts[i][2])


if __name__ == "__main__":
    if sys.argv[1:2] == ["select"]:
        select(sys.argv[2], sys.argv[3], int(sys.argv[4]))
    else:
        evaluate(sys.argv[2:])
