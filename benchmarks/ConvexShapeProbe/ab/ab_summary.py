#!/usr/bin/env python3
# ab_summary.py <usable wanted> <planned> <rows or log files...>: misses first. Right: judged right by the limits of ../summary.py, and repair + decomposition within 120 s.
import json, re, statistics, sys
wanted, planned = int(sys.argv[1]), int(sys.argv[2])
rows = [json.loads(re.sub(r"^.*?ROW ", "", l)) for f in sys.argv[3:] for l in open(f) if "ROW {" in l or l.startswith("{")]

def shape(r):
    return r.get("status") in ("Success", "ok") and "gap_max" in r and not r["bad_hulls"] and r["gap_max"] <= 0.01 and r["excess_max"] <= 0.05

def right(row, arm, repair=True):
    r = row.get(arm) or row["new"] if arm == "nogrid" else row[arm]
    return shape(r) and r["seconds"] + (row["repair_s"] if repair and arm != "coacd" else 0) <= 120

for r in rows:
    if "planted" in r:
        p = {k: dict(v, status="Success") for k, v in r["planted"].items()}
        assert shape(p["same"]) and p["small"]["gap_max"] > 0.01 and p["large"]["excess_max"] > 0.05 and p["open"]["bad_hulls"], f"judge wrong on a planted case: {p}"
    if r.get("canary"):
        assert r["old"]["status"] == "CutFailed" and r["new"]["status"] == "Success" and r["new"]["uncentered"] and shape(r["new"]), f"canary wrong: {r}"
cases = sorted((r for r in rows if "index" in r), key=lambda r: r["index"])
assert len({r["index"] for r in cases}) == len(cases), "a model twice"
print(f"planned {planned}, rows {len(cases)}" + ("" if len(cases) == planned else " INCOMPLETE"))
usable = [r for r in cases if "skipped" not in r]
print("skipped:", *[f"{r['index']} {r['model'][:8]} {r['skipped']}" for r in cases if "skipped" in r], sep="\n  ")
usable = usable[:wanted]; n = len(usable)
last = usable[-1]["index"] if usable else -1
print(f"first {n} usable, up to position {last}; skipped before that: {sum('skipped' in r and r['index'] < last for r in cases)}")
def line(r, arm):
    x = r.get(arm)
    if not x: return f"{arm}: -"
    return f"{arm}: {x['status']} {x.get('hulls', 0)} {x['seconds']:.1f}s" + (f" gap {x['gap_max']:.4f} exc {x['excess_max']:.4f}" if "gap_max" in x else "") + "".join(f" {k}" for k in ("overlap", "uncentered", "proxy") if x.get(k)) + (f" [{x['error']}]" if x.get("error") else "")
def show(title, rs):
    print(f"{title}: {len(rs)}")
    for r in rs: print(f"  {r['index']} {r['model'][:8]} {r['tris']} tris, repair {r['repair_s']:.1f}s | " + " | ".join(line(r, a) for a in ("old", "new", "nogrid", "coacd")))
show("MISSED by new", [r for r in usable if not right(r, "new")])
show("LOST (right on old, not on new)", [r for r in usable if right(r, "old") and not right(r, "new")])
show("GAINED", [r for r in usable if right(r, "new") and not right(r, "old")])
show("above 50,000 triangles", [r for r in usable if r["tris"] > 50000])
show("below 50,000 triangles, old Success, other hulls", [r for r in usable if r["tris"] <= 50000 and r["old"]["status"] == "Success" and r["new"].get("hash") != r["old"]["hash"]])
for a in ("old", "new", "nogrid", "coacd"):
    print(f"{a}: right {sum(right(r, a) for r in usable)}/{n}; without the repair time {sum(right(r, a, False) for r in usable)}/{n}")
for a in ("old", "new"):
    t = [r[a]["seconds"] for r in usable]; s = [r[a]["seconds"] + r["repair_s"] for r in usable]
    print(f"{a}: decomposition median {statistics.median(t):.1f} s, longest {max(t):.1f} s; with repair median {statistics.median(s):.1f} s, longest {max(s):.1f} s; overlapping pieces allowed: {sum(bool(r[a].get('overlap')) for r in usable)}")
still = [r for r in usable if not shape(r["old"]) and not shape(r["new"])]
if still: print("time on models that fail on both, old -> new:", ", ".join(f"{r['model'][:8]} {r['old']['seconds']:.1f} -> {r['new']['seconds']:.1f}" for r in still))
both = [r for r in usable if right(r, "new") and right(r, "coacd")]
if both: print(f"pieces new/CoACD median {statistics.median(r['new']['hulls'] / r['coacd']['hulls'] for r in both):.2f} on {len(both)} both right; new median {statistics.median(r['new']['hulls'] for r in both)}, CoACD {statistics.median(r['coacd']['hulls'] for r in both)}")
if len(cases) != planned: sys.exit(1)
