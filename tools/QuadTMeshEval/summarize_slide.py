"""Summary of the surface untangle + slide probe rows (issue #2535): numbers only, judged against the pre-registration."""
import json, sys, glob, collections

rows = []
for f in sorted(glob.glob(sys.argv[1] + "/**/rows.jsonl", recursive=True)):
    for line in open(f):
        line = line.strip()
        if line.startswith("{"):
            try: rows.append(json.loads(line))
            except ValueError: pass
by = collections.defaultdict(list)
for r in rows: by[r.get("group", r.get("status", "?"))].append(r)
print("rows:", len(rows), {k: len(v) for k, v in by.items()})
fail = by.get("failing_flipped", [])
ok = [r for r in fail if r.get("post_oracle_ok")]
print(f"failing_flipped: {len(fail)}; strictly valid after the pass: {len(ok)}  (success line >= 15 of the 50)")
folds0 = [r["folds_before"] for r in fail if "folds_before" in r]
folds1 = [r["folds_after"] for r in fail if "folds_after" in r]
if folds0: print(f"folds before: median {sorted(folds0)[len(folds0)//2]}, sum {sum(folds0)}; after: median {sorted(folds1)[len(folds1)//2]}, sum {sum(folds1)}; zero-fold rows {sum(1 for x in folds1 if x == 0)}")
print("stop reasons:", dict(collections.Counter(r.get("stop") for r in fail)))
zero = [r for r in fail if r.get("folds_after") == 0 and not r.get("post_oracle_ok")]
print(f"zero folds but oracle not ok: {len(zero)} (reasons: topo_ok={collections.Counter(r.get('post_topo_ok') for r in zero)}, hausdorff>1={sum(1 for r in zero if (r.get('post_hausdorff_max_s') or 0) > 1)})")
valid = by.get("valid", [])
print(f"valid group: {len(valid)}; oracle_ok {sum(1 for r in valid if r.get('base_oracle_ok'))}; noop identical {sum(1 for r in valid if r.get('noop_identical'))}; noop folds>0 {sum(1 for r in valid if r.get('noop_folds'))}")
other = by.get("failing_other", [])
print(f"failing for another reason (not folds): {len(other)}", dict(collections.Counter((r.get('base_reason') or '').split(':')[0] for r in other)))
h = sorted(r["post_hausdorff_max_s"] for r in ok if r.get("post_hausdorff_max_s") is not None)
if h: print(f"Hausdorff (edges) of the repaired rows: median {h[len(h)//2]}, max {h[-1]}")
t = sorted(r["slide_s"] for r in fail if r.get("slide_s") is not None)
if t: print(f"post-pass seconds: median {t[len(t)//2]}, max {t[-1]}")
print("\nid, group, folds_before, folds_after, stop, sweeps, pinned, faces, slide_s, post_oracle_ok, post_haus")
for r in sorted(rows, key=lambda r: str(r.get("id"))):
    print(",".join(str(r.get(k, "")) for k in ["id", "group", "folds_before", "folds_after", "stop", "sweeps", "pinned", "faces", "slide_s", "post_oracle_ok", "post_hausdorff_max_s"]))
