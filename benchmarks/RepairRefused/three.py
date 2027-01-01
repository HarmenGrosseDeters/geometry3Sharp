#!/usr/bin/env python3
"""Repair of beta 1, of master and of the new version on many files (#3248; measuring branch only, not for merging).

  three.py run cases.csv rows.jsonl --data DIR [--shard 0 --shards 1 --first 0 --files 0 --jobs 3 --minutes 17]
  three.py summary rows*.jsonl [--planned N --shards N]

cases.csv: source,id,path. Plain defaults, one process per version and file, the same probe source built against each library (bin_beta, bin_master, bin_new next to this script). A row holds public ids,
counts, shares, times, marks and hashes of the results: no geometry, no path. A file is deleted after its row.
"""
import argparse, csv, hashlib, json, os, queue, subprocess, sys, tempfile, threading, time, urllib.error, urllib.request
from collections import Counter
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("G3_THINGI") or os.path.join(HERE, "..", "MeshAutoRepairThingi"))
import random_rates as rr
import run_autorepair as ra
ARMS, LIMIT, LID = ("beta", "master", "new"), 240.0, 0.001
GROUPS = ("none", "overlaps", "small_holes", "large_hole", "turned_small", "turned", "unknown")     # (#4098 comment 8117083461)
LOCK, NEXT = threading.Lock(), [0.0]


def probe(arm, *args, seconds=LIMIT):
    return ra._run_subprocess_json(["dotnet", os.path.join(HERE, "bin_" + arm, "probe.dll"), *args], seconds)


def group(d):
    if not d or "dmg_largest_lid" not in d:
        return "unknown"
    small = d["dmg_largest_lid"] <= LID
    if d["dmg_turned_edges"] > 0:
        return "turned_small" if small else "turned"
    if d["dmg_open_edges"] == 0:
        return "overlaps" if d["dmg_crossings"] else "none"
    return "small_holes" if small else "large_hole"


def repair(arm, src, td):
    out = os.path.join(td, "out.g3ar")
    if os.path.exists(out):
        os.remove(out)
    d, wall, late, crashed, _ = probe(arm, "def", src, out)
    d = d if isinstance(d, dict) else {}
    r = {"state": "timeout" if late else "crash" if crashed or "ok" not in d else "ok" if d["ok"] else "refused", "ms": round(d.get("ms") or wall)}
    r.update({k: d[k] for k in ("out", "path", "marks", "reason", "wrap", "filled", "missing", "share", "sentence", "peak", "phases") if d.get(k) not in (None, "")})
    r["warned"] = "rough shell" in (d.get("warning") or "")
    if os.path.exists(out) and not late:
        with open(out, "rb") as f:
            r["sha"] = hashlib.sha256(f.read()).hexdigest()[:16]
    return r


def arms(src, td, key):
    k = int(hashlib.sha256(key.encode()).hexdigest(), 16) % 3
    return {a: repair(a, src, td) for a in ARMS[k:] + ARMS[:k]}


def fetch(url, dst):
    with LOCK:
        time.sleep(max(0.0, NEXT[0] - time.monotonic()))
        NEXT[0] = time.monotonic() + 0.25
    for t in range(8):
        try:
            urllib.request.urlretrieve(url, dst)
            return True
        except urllib.error.HTTPError as e:
            if e.code in (404, 410):
                return False
            time.sleep(20 * (t + 1))
        except OSError:
            time.sleep(5 * (t + 1))
    return False


# a web file of the run before (place 40000 to 40299), refused by master; the wrap that both readers called right there has this hash
KNOWN = ("1ba58525951d4485b8a31812e0eeae39", "glbs/000-150/1ba58525951d4485b8a31812e0eeae39.glb", "17dc95f3d1624b84")


def canary(td):
    src, box = os.path.join(td, "in.g3ar"), ra._make_box_verts_tris
    rr.write_canary(src)
    r = {"boxes": arms(src, td, "boxes")}
    # (a box and a sheet through it: master loses the sheet and refuses, the new version gives the warned wrap)
    ra.write_g3ar(src, *ra._merge_meshes(*box(0, 0, 0, 1, 1, 1), [(-.5, -.5, .5), (1.5, -.5, .5), (1.5, 1.5, .5), (-.5, 1.5, .5)], [(0, 1, 2), (0, 2, 3)]))
    r["sheet"] = arms(src, td, "sheet")
    ra.write_g3ar(src, *ra._merge_meshes(*box(0, 0, 0, 1, 1, 1), *box(.05, .05, .05, .95, .95, .95)))      # (both outward: a hollow or a body in a body?)
    r["nested"] = arms(src, td, "nested")
    f = os.path.join(td, "known.glb")
    if not fetch(rr.BASES["web"] + KNOWN[1], f) or subprocess.run(["dotnet", os.path.join(HERE, "bin_master", "probe.dll"), "load", f, src], capture_output=True, timeout=120).returncode:
        return False
    r["known"] = arms(src, td, "known")
    print("canary", json.dumps(r), flush=True)
    if r["known"]["master"]["state"] != "refused" or r["known"]["new"].get("sha") != KNOWN[2]:
        return False
    b, s, n = r["boxes"], r["sheet"], r["nested"]
    return (all(b[a]["state"] == "ok" and b[a]["marks"] == "None" for a in ARMS) and b["master"]["sha"] == b["new"]["sha"] and s["master"]["state"] == "refused" and s["new"]["state"] == "ok"
            and s["new"]["warned"] and all(n[a]["state"] == "refused" and n[a]["reason"].startswith("nesting ambiguous") for a in ARMS))


def one(c, data, td):
    row = {"id": c["id"], "source": c["source"], "place": c["place"]}
    f, src = os.path.join(data, os.path.basename(c["path"])), os.path.join(td, "in.g3ar")
    try:
        if not fetch(rr.BASES[c["source"]] + c["path"], f):
            return {**row, "state": "not_fetched"}
        p = subprocess.run(["dotnet", os.path.join(HERE, "bin_master", "probe.dll"), "load", f, src], capture_output=True, text=True, timeout=120)
        if p.returncode or p.stdout.strip() in ("", "0"):
            return {**row, "state": "load_failed" if p.returncode else "no_triangles"}
        d, _, late, crashed, _ = probe("master", "damage", src, seconds=60)
        d = d if d and not late and not crashed else {}
        return {**row, "state": "", "tris": int(p.stdout), "group": group(d), "lid": d.get("dmg_largest_lid"), "parts": d.get("dmg_parts"), "new": repair("new", src, td)}      # (the rows of the other versions are those of the runs before)
    except subprocess.TimeoutExpired:
        return {**row, "state": "load_timeout"}
    finally:
        if os.path.exists(f):
            os.remove(f)


def run(a):
    data = os.path.abspath(a.data)
    if os.path.commonpath([data, ra.REPO_ROOT]) == ra.REPO_ROOT:
        sys.exit("--data must be outside the repository")
    os.makedirs(data, exist_ok=True)
    cases = [dict(c, place=i) for i, c in enumerate(csv.DictReader(open(a.cases, newline="", encoding="utf-8")))]
    cases = cases[a.first:a.first + a.files if a.files else None][a.shard::a.shards]
    start = time.monotonic()

    def emit(row):
        with LOCK:
            open(a.rows, "a", encoding="utf-8").write(json.dumps(row) + "\n")
            print("row|", json.dumps(row), flush=True)
    with tempfile.TemporaryDirectory(dir=data) as td:
        ok = canary(td)
    emit({"canary": ok, "shard": a.shard, "commits": os.environ.get("G3_COMMITS", "")})
    if not ok:
        sys.exit("CANARY FAILED: the run is invalid")
    todo = queue.Queue()
    for c in cases:
        todo.put(c)

    def work():
        with tempfile.TemporaryDirectory(dir=data) as td:
            while True:
                try:
                    c = todo.get_nowait()
                except queue.Empty:
                    return
                if time.monotonic() - start > 60 * a.minutes:
                    emit({"id": c["id"], "source": c["source"], "place": c["place"], "state": "not_started"})
                    continue
                try:
                    emit(one(c, data, td))
                except Exception as e:
                    emit({"id": c["id"], "source": c["source"], "place": c["place"], "state": "script_error " + type(e).__name__})
    ts = [threading.Thread(target=work) for _ in range(a.jobs)]
    [t.start() for t in ts]
    [t.join() for t in ts]


def summary(a):
    can, rows = [], {}
    for p in a.rows:
        for x in open(p, encoding="utf-8"):
            r = json.loads(x[x.index("row| ") + 5:] if "row| " in x else x)
            can.append(r) if "canary" in r else rows.__setitem__(r["id"], r)
    good = [r for r in rows.values() if not r["state"]]
    print(f"canary right in {sum(c['canary'] for c in can)} of {a.shards or len(can)} jobs, libraries {sorted({c['commits'] for c in can})}")
    print(f"{len(rows)} files of {a.planned or '?'}, {len(good)} repaired; the others: {dict(Counter(r['state'] for r in rows.values() if r['state']))}\n")
    if good and "beta" not in good[0]:
        print("new version only:", dict(Counter(r["new"]["state"] for r in good)), dict(Counter(r["new"].get("marks") for r in good)))
        return 0 if can and all(c["canary"] for c in can) and (not a.planned or len(rows) == a.planned) and (not a.shards or len(can) == a.shards) else 3
    for g in (*GROUPS, "all"):
        sub = [r for r in good if g in ("all", r["group"])]
        if sub:
            print(f"{g}: {len(sub)} files")
            for m in ARMS:
                c = Counter(("unmarked" if r[m]["marks"] == "None" else "marked" if not r[m].get("wrap") else "wrap of the file") if r[m]["state"] == "ok" else r[m]["state"] for r in sub)
                print(f"  {m:7}" + ", ".join(f"{k} {v}" for k, v in sorted(c.items())) + f"; {sum(r[m]['ms'] for r in sub) / 1000:.0f} s, above 20 s {sum(r[m]['ms'] > 20000 for r in sub)}")
    ok = lambda r, m: r[m]["state"] == "ok"
    same = lambda r, x, y: all(r[x].get(k) == r[y].get(k) for k in ("state", "marks", "sha"))
    print("\nBITS, master has a result and the new one differs (must be none, timeouts apart):", [r["id"] for r in good if ok(r, "master") and not same(r, "master", "new")] or "none")
    print("NO WARNING, a new result without one (must be none):", [r["id"] for r in good if not ok(r, "master") and ok(r, "new") and not r["new"]["warned"]] or "none")
    print("nesting ambiguous on master, a result in the new one (must be none):", [r["id"] for r in good if r["master"].get("reason", "").startswith("nesting") and ok(r, "new")] or "none")
    print("results of beta 1 that the new version refuses:", [r["id"] for r in good if ok(r, "beta") and not ok(r, "new")] or "none")
    print("beta 1 differs from master:", sum(not same(r, "beta", "master") for r in good), " new differs from master:", sum(not same(r, "new", "master") for r in good), " beta 1 differs from new:", sum(not same(r, "beta", "new") for r in good))
    left = [r["place"] for r in rows.values() if r["state"] in ("not_started", "not_fetched")]
    if left:
        print("INCOMPLETE, places not reached:", sorted(left))
    return 0 if can and all(c["canary"] for c in can) and (not a.planned or len(rows) == a.planned) and (not a.shards or len(can) == a.shards) else 3


ap = argparse.ArgumentParser()
sp = ap.add_subparsers(dest="cmd", required=True)
p = sp.add_parser("run")
p.add_argument("cases"); p.add_argument("rows"); p.add_argument("--data", required=True); p.add_argument("--minutes", type=float, default=17)
for k, v in (("shard", 0), ("shards", 1), ("first", 0), ("files", 0), ("jobs", 3)):
    p.add_argument("--" + k, type=int, default=v)
p = sp.add_parser("summary")
p.add_argument("rows", nargs="+"); p.add_argument("--planned", type=int, default=0); p.add_argument("--shards", type=int, default=0)
a = ap.parse_args()
sys.exit(run(a) if a.cmd == "run" else summary(a))
