#!/usr/bin/env python3
"""Two libraries on the same models, by the registration on #4520.  compare.py DIR [DIR ...]  (rows-old-*.jsonl, rows-new-*.jsonl)"""
import collections, glob, json, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge

def lost(r):
    """the reasons the shape counts as lost"""
    l = []
    if max(r.get("max_mr", 0), r.get("max_rm", 0)) > 0.02: l.append("distance")
    if abs(r.get("closed_volume_change", 0)) > 0.0500001: l.append("volume")
    if r.get("worst_big_part_volume_change", 0) > 0.2500001: l.append("part_volume")
    if r.get("parts_in") != r.get("parts_out"): l.append("parts")
    return l

def refused(r):
    return "faults" not in r or "empty" in r["faults"] or "not_finite" in r["faults"]

def stats(rows):
    done = [r for r in rows if not refused(r)]
    right = [r for r in done if not judge.misses(r)]
    wrong = [r for r in done if judge.misses(r)]
    missed = [r["tris_out"] / r["target"] for r in done if "target" in r and r["tris_out"] > r["target"]]
    sec = [r["seconds"] for r in done]
    return {"n": len(rows), "right": len(right), "right_and_defect_free": sum(not r["faults"] for r in right),
            "wrong_marked": sum(bool(r["flag"]) for r in wrong), "wrong_unmarked": sum(not r["flag"] for r in wrong),
            "refused": len(rows) - len(done), "lost": sum(bool(lost(r)) for r in done),
            "lost_unmarked": sum(bool(lost(r)) and not r["flag"] for r in done),
            "defects": sum(bool(r["faults"]) for r in done),
            "count_missed": len(missed), "factor_median": round(statistics.median(missed), 3) if missed else None,
            "factor_max": round(max(missed), 2) if missed else None,
            "s_median": statistics.median(sec) if sec else None, "s_max": max(sec, default=None), "over_20s": sum(s > 20 for s in sec)}

def main():
    data = {}
    for v in ("old", "new"):
        files = [f for d in sys.argv[1:] for f in glob.glob(os.path.join(d, f"**/rows-{v}-*.jsonl"), recursive=True)]
        data[v], canaries = judge.load(files)
        bad = [c for c in canaries if c["canary"] != "canary ok" or c["exit"] != 0]
        print(f"{v}: {len(files)} files, {len(canaries)} canaries, bad {len(bad)}, {len({i for i, _ in data[v]})} models")
        if not canaries or bad: sys.exit("INVALID")
    ops = sorted({op for _, op in data["old"]} | {op for _, op in data["new"]})
    for op in ops:
        keys = sorted({i for i, o in list(data["old"]) + list(data["new"]) if o == op})
        a, b = data["old"], data["new"]
        both = [i for i in keys if (i, op) in a and (i, op) in b]
        print(f"\n== {op}: {len(both)} models with both, only old {sum((i,op) not in b for i in keys)}, only new {sum((i,op) not in a for i in keys)}")
        for v in ("old", "new"):
            print(f"  {v}", stats([data[v][(i, op)] for i in keys if (i, op) in data[v]]))
        same = [i for i in both if a[(i, op)].get("hash") and a[(i, op)]["hash"] == b[(i, op)].get("hash")]
        print(f"  bit-identical {len(same)} of {len(both)}")
        ratios = [b[(i, op)]["seconds"] / a[(i, op)]["seconds"] for i in both if a[(i, op)].get("seconds", 0) > 0.05 and "seconds" in b[(i, op)]]
        if ratios: print(f"  time new/old (old > 0.05 s, {len(ratios)}): median {statistics.median(ratios):.2f} max {max(ratios):.1f}")
        for i in both:
            x, y = a[(i, op)], b[(i, op)]
            if refused(x) or refused(y):
                if refused(x) != refused(y): print(f"  REFUSED {'newly' if refused(y) else 'no longer'} {i} {x.get('verdict')} -> {y.get('verdict')}")
                continue
            mx, my = judge.misses(x), judge.misses(y)
            what = []
            if not mx and my: what.append(f"right->wrong {my}")
            if not lost(x) and lost(y): what.append(f"shape newly lost {lost(y)}")
            if set(f.split(":")[0] for f in y["faults"]) - set(f.split(":")[0] for f in x["faults"]): what.append(f"new defect {y['faults']}")
            if what:
                print(f"  WORSE {i} {x['source']} tris {x['tris_in']} -> {x['tris_out']}/{y['tris_out']}: " + "; ".join(what)
                      + f" | max {max(x.get('max_mr',0),x.get('max_rm',0)):.4f}->{max(y.get('max_mr',0),y.get('max_rm',0)):.4f}"
                      + f" vol {x.get('closed_volume_change',0):+.3f}->{y.get('closed_volume_change',0):+.3f} {y.get('shape_status','')}")

if __name__ == "__main__":
    main()
