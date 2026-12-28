#!/usr/bin/env python3
"""Judge the rows of `run.py --ids` (command "defaults") against the bars of #2229 (comment 8147413344), and compare any two arms.

  judge.py rows*.jsonl [run.log ...]                       table of all arms
  judge.py rows... --compare r10_def r10_on                two arms of the same rows, paired by model
  judge.py rows... --compare remesh remesh --b new*.jsonl  the same or another arm of a second run (--b: its files)

The arm's name picks the bars: it starts with r50, r25, r10 (Reducer) or remesh (Remesher)."""
import argparse, collections, json, statistics, sys

# max distance / D, index of the share-within threshold (0.2, 0.4, 1 % of D; 3 = H / 4), volume, area, normal consistency
BARS = {"r50": (0.005, 0, 0.005, 0.01, 0.98), "r25": (0.01, 1, 0.01, 0.02, 0.96), "r10": (0.02, 2, 0.02, 0.05, 0.92),
        "remesh": (None, 3, 0.01, 0.02, 0.97)}
SHARP_AT = 1    # sharp edges count as found again within 0.4 % of D

def load(files):
    data, canaries = {}, []
    for f in files:
        for line in open(f):
            line = line[5:] if line.startswith("row| ") else line
            if not line.startswith("{"):
                continue
            r = json.loads(line)
            if "canary" in r:
                canaries.append(r)
            elif "op" in r and "start" not in r:
                data[(r["id"], r["op"])] = r
    # a result that is bit for bit that of another arm takes its measures
    for key, r in list(data.items()):
        if r.get("same_bits"):
            twin = data.get((r["id"], r["same_as"]))
            data[key] = {**twin, **r} if twin else r
    return data, canaries

def misses(r):
    """the bars the result misses; its defects are counted apart (r["faults"])"""
    k = r["op"].split("_")[0]
    if "normals" not in r:
        return ["no_result"]
    mx, at, vol, area, normals = BARS[k]
    m = []
    if mx is not None and max(r["max_mr"], r["max_rm"]) > mx: m.append("max")
    if k == "remesh" and r["limit_over_diag"] and max(r["max_mr"], r["max_rm"]) > r["limit_over_diag"]: m.append("max")
    if min(r["within_mr"][at], r["within_rm"][at]) < 0.99: m.append("p99")
    if abs(r.get("volume_change", 0)) > vol: m.append("volume")
    if abs(r.get("area_change", 0)) > area: m.append("area")
    if r["normals"] < normals: m.append("normals")
    if any(x.startswith(("parts", "genus", "borders")) for x in r["faults"]): m.append("topology")
    if k == "remesh":
        if not 0.8 <= r["edge_over_h_median"] <= 1.2: m.append("edge_median")
        if r["edge_in_half_to_1_5"] < 0.9: m.append("edge_share")
        if r["min_angle_median"] < 40: m.append("angle")
        if not r["op"].startswith("remesh_def") and "sharp_found" in r and r["sharp_found"][SHARP_AT] < 0.9: m.append("sharp")
    return m

MEASURES = ["seconds", "max_mr", "max_rm", "mean_mr", "mean_rm", "volume_change", "area_change", "normals",
            "min_angle_median", "min_angle_p1", "edge_in_half_to_1_5", "tris_out"]

def table(data):
    arms = collections.defaultdict(list)
    for (_, op), r in data.items():
        arms[op].append(r)
    for op, rows in sorted(arms.items()):
        done = [r for r in rows if "faults" in r]
        c = collections.Counter(m for r in done for m in misses(r))
        print(f"{op:14} n={len(rows):3} no_result={len(rows) - len(done):3} defect_free={sum(not r['faults'] for r in done):3} "
              f"right={sum(not misses(r) for r in done):3} both={sum(not r['faults'] and not misses(r) for r in done):3} {dict(c)}")
    chk = [r for r in data.values() if "repeated" in r]
    if chk:
        for p in ("r50", "r25", "r10"):
            l = [r for r in chk if r["op"].startswith(p + "_")]
            if not l:
                continue
            ratio = [r["check_s"] / r["plain_s"] for r in l if r["plain_s"] > 0]
            extra = [r["repeat_s"] for r in l if r["repeated"]]
            differ = [r["id"] for r in l if r.get("same_bits") is False]
            print(f"check {p}: n={len(l)} repeated={len(extra)} check/plain median={statistics.median(ratio):.2f} "
                  f"copy MB max={max(r['copy_mb'] for r in l)} repeat s max={max(extra, default=0)} NOT_BIT_IDENTICAL={differ}")

def compare(a, b, op_a, op_b):
    pairs = [(a[(i, op_a)], b[(i, op_b)]) for i, o in a if o == op_a and (i, op_b) in b]
    pairs = [(x, y) for x, y in pairs if "faults" in x and "faults" in y]
    print(f"{op_a} -> {op_b}: {len(pairs)} models with both")
    for name, ok in (("defect free", lambda r: not r["faults"]), ("right", lambda r: not misses(r))):
        print(f"  {name}: {sum(ok(x) for x, _ in pairs)} -> {sum(ok(y) for _, y in pairs)}, "
              f"lost {sum(ok(x) and not ok(y) for x, y in pairs)}, gained {sum(ok(y) and not ok(x) for x, y in pairs)}")
    for m in MEASURES:
        v = [(x[m], y[m]) for x, y in pairs if m in x and m in y]
        if not v:
            continue
        ratio = [abs(q) / abs(p) for p, q in v if p]
        print(f"  {m:20} median {statistics.median(p for p, _ in v):.5g} -> {statistics.median(q for _, q in v):.5g}"
              + (f", per model |b|/|a| median {statistics.median(ratio):.3f}, max {max(ratio):.3g}" if ratio else ""))

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="+"); p.add_argument("--compare", nargs=2, metavar=("A", "B")); p.add_argument("--b", nargs="+")
    a = p.parse_args()
    data, canaries = load(a.files)
    other, more = load(a.b) if a.b else (data, [])
    bad = [c for c in canaries + more if c["canary"] != "canary ok" or c["exit"] != 0]
    if not canaries or bad:
        sys.exit(f"INVALID: canary missing or wrong: {bad}")
    if a.compare:
        compare(data, other, *a.compare)
    else:
        table(data)

if __name__ == "__main__":
    main()
