# Summary of the boolean-trace workflow: per class (normal / size) the phase table of `profile` (median over pairs of the
# phase's share and ms), GC and allocation, and the shares of the shared CPU categories of the sampling profiles
# (benchmarks/ExtremeBooleans/speedscope_categories.py). Input: rows.jsonl (one `profile` row per pair and operation, with
# "pair" and "class" added) and cats.jsonl (one speedscope_categories line per pair, with "pair" and "class" added).
# No geometry: ids, times and shares only.
#   python3 boolean_trace_summary.py rows.jsonl cats.jsonl
import json, statistics, sys, collections

def load(p):
    try: return [json.loads(l) for l in open(p) if l.strip().startswith("{")]
    except FileNotFoundError: return []

TOP = ("input", "setup", "intersections", "merge", "triangulation", "classification", "assembly", "rounding")
SUB = ("intersections.pairs", "intersections.trees", "merge.points", "simplify")   # inside a top-level phase (shown, not summed)

def total(r): return sum(r["phases_ms"].get(k, 0) for k in TOP)

def med(x): return statistics.median(x) if x else float("nan")

rows = [r for r in load(sys.argv[1]) if r.get("ok") and "phases_ms" in r]
cats = load(sys.argv[2])
for cls in sorted({r["class"] for r in rows}):
    rs = [r for r in rows if r["class"] == cls]
    print(f"\n### {cls}: {len(rs)} operations on {len({r['pair'] for r in rs})} pairs, median phase sum {med([total(r) for r in rs]):.0f} ms\n")
    tot = {r["pair"] + r["op"]: total(r) for r in rs}
    names = collections.Counter({k: 1 for k in TOP + SUB})
    print("| phase | median ms | median share of the phase sum | max share |\n|---|---|---|---|")
    for k, _ in sorted(names.items(), key=lambda kv: -med([r["phases_ms"].get(kv[0], 0) / max(tot[r["pair"] + r["op"]], 1) for r in rs])):
        sh = [r["phases_ms"].get(k, 0) / max(tot[r["pair"] + r["op"]], 1) for r in rs]
        print(f"| {k} | {med([r['phases_ms'].get(k, 0) for r in rs]):.0f} | {100 * med(sh):.1f} % | {100 * max(sh):.1f} % |")
    print(f"\nGC pause median {med([r['gc']['pause_ms'] for r in rs]):.0f} ms ({100 * med([r['gc']['pause_ms'] / max(total(r), 1) for r in rs]):.1f} % of the time), gen2 median {med([r['gc']['gen2'] for r in rs]):.0f}, allocated median {med([r['alloc_mb'] for r in rs]):.0f} MB, per result triangle {med([r['alloc_mb'] * 1048576 / max(r['triangles'], 1) for r in rs]):.0f} B")
    cs = [c for c in cats if c.get("class") == cls and "gc" in c]
    if cs:
        keys = [k for k in cs[0] if k not in ("class", "pair", "trace", "cpu_ms")]
        print("\nCPU samples by category (median share over pairs): " + ", ".join(f"{k} {med([c[k] for c in cs if isinstance(c.get(k), (int, float))]):.1f} %" for k in keys))
