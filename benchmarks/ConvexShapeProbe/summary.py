#!/usr/bin/env python3
# summary.py <rows.jsonl> <planned>: right by shape for both tools, as registered on #4466 (canary row first).
import json, math, statistics, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
canary, rows = rows[0], rows[1:]

def why(r, k=1):
    if r.get("status") not in ("Success", "ok") or "gap_max" not in r: return ["no result"]
    out = []
    if r["bad_hulls"]: out.append("piece not closed or not convex")
    if r["gap_max"] > 0.01 * k: out.append("input outside the pieces")
    if r["excess_max"] > 0.05 * k: out.append("pieces stick out")
    return out

for tool in ("ours", "coacd"):
    c = canary[tool]
    assert why(c) == [] and c["hulls"] == 1 and abs(c["volume_ratio"] - 1) < 1e-9, f"canary wrong ({tool}): {c}"
small, large, hole = (dict(j, status="Success") for j in canary["planted"])
assert why(small) == ["input outside the pieces"], f"planted small piece not found: {small}"
assert why(large) == ["pieces stick out"], f"planted large piece not found: {large}"
assert "piece not closed or not convex" in why(hole), f"planted open piece not found: {hole}"
used = [r for r in rows if "skipped" not in r["ours"]]
print(f"planned {sys.argv[2]}, rows {len(rows)}, skipped {len(rows) - len(used)}, compared {len(used)}, repaired first {sum(bool(r['ours'].get('repaired')) for r in used)}")
for r in rows:
    if "skipped" in r["ours"]: print("skipped", r["model"], r["ours"])
if len(rows) != int(sys.argv[2]): print("INCOMPLETE")
for k in (1, 2):
    a = [not why(r["ours"], k) for r in used]; b = [not why(r["coacd"], k) for r in used]
    n = len(used); x = sum(p and not q for p, q in zip(a, b)); y = sum(q and not p for p, q in zip(a, b))
    diff = (x - y) / n; se = math.sqrt(max(x + y - (x - y) ** 2 / n, 0)) / n
    print(f"limits x{k}: ours right {sum(a)}/{n}, CoACD {sum(b)}/{n}, ours only {x}, CoACD only {y}, difference {100*diff:+.1f} points, lower 95 % {100*(diff-1.645*se):+.1f}")
    both = [r["ours"]["hulls"] / r["coacd"]["hulls"] for r, p, q in zip(used, a, b) if p and q]
    if both: print(f"  hull count ours/CoACD on {len(both)} both right: median {statistics.median(both):.2f}")
for tool in ("ours", "coacd"):
    failed = {}
    for r in used:
        for w in why(r[tool]): failed[w] = failed.get(w, 0) + 1
    print(tool, "failures:", failed, "median seconds:", round(statistics.median(r[tool].get("seconds", 120) for r in used), 2), "max:", round(max(r[tool].get("seconds", 120) for r in used), 1))
