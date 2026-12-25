"""Review of #3913: how apart are the sets? Counts only. Same model or partner, same thing (upload), same author, same numbers of corners and triangles."""
import csv, glob, hashlib, json, os, sys, tempfile, urllib.request
BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/metadata/"
S = {os.path.basename(p)[:-5]: json.load(open(p)) for p in glob.glob(sys.argv[1] + "/**/*.json", recursive=True)}
mod = lambda r: r["params"].split(":")[0].split(",")
early = {x for k, v in S.items() if not k.startswith("confirm") for r in v for x in mod(r)}; new = [mod(r) for r in S["confirm_default"]]; fresh = {x for m in new for x in m}; main = {m[0] for m in new}
print("sets", {k: len(v) for k, v in S.items()}, "fresh ids by hash", hashlib.sha256(" ".join(r["id"] for r in S["confirm_default"]).encode()).hexdigest()[:16])
print("models: earlier %d, fresh %d, in both %d" % (len(early), len(fresh), len(early & fresh)))
known = set("101451 1102667 131152 1368057 144644 190679 190814 198564 20612 42327 486343 498458 56483".split()); print("fresh models among the lane's own", len(fresh & known)); early |= known
import collections
for f in ("input_summary.csv", "contextual_data.csv", "geometry_data.csv", "input_summary.txt"):
    try: rows = list(csv.DictReader(open(urllib.request.urlretrieve(BASE + f)[0], encoding="utf-8", errors="replace")))
    except Exception as e: print(f, "not there:", e); continue
    print(f, len(rows), "columns", ",".join(rows[0])[:400]); low = {k.strip().lower().replace(" ", "_"): k for k in rows[0]}; idc = low.get("file_id") or low.get("id")
    if not idc: continue
    at = {r[idc].strip(): r for r in rows}
    for c in ("thing_id", "author"):
        if c in low:
            g = lambda s: {at[x][low[c]] for x in s if x in at}; print("  same %s in both: %d of %d fresh; repeated inside the fresh set: %d" % (c, len({x for x in main if x in at and at[x][low[c]] in g(early)}), len(main), len(main) - len(g(main))))
    if "num_faces" in low and "num_vertices" in low:
        k = lambda x: (at[x][low["num_faces"]], at[x][low["num_vertices"]]); print("  same numbers of corners and triangles in both: %d of %d; repeated inside: %d" % (len({x for x in main if x in at and k(x) in {k(y) for y in early if y in at}}), len(main), len(main) - len({k(x) for x in main if x in at})))
