#!/usr/bin/env python3
# ab.py <ids> <work> <rows.jsonl> <old build> <new build> --shard I --shards N --first F --count C
# One repair per model, then both library versions (plain defaults) on the same mesh, and the new one without its coarse search copy
# on meshes above 50,000 triangles; CoACD 1.0.14 as in run.py; all judged by ../judge.py (#4710). Rows are printed: ids, counts and distances only.
import json, os, subprocess, sys, time, urllib.request
import numpy as np
from scipy.spatial import ConvexHull, distance
here = os.path.dirname(os.path.abspath(__file__))
REVISION = "556637099bf4fa79ea7b239d0d9c328b8a2e9ac8"
coacd = os.path.join(here, "../../ConvexDecompositionBenchmark/run_coacd.py")
ids, work, out, old, new = sys.argv[1:6]
opt = {k: int(sys.argv[sys.argv.index("--" + k) + 1]) for k in ("shard", "shards", "first", "count")}
LIMIT = 120
CANARY = ("000-003", "d80329427cbf44d6b27a15dae3d8d15e")   # known: old CutFailed, new Success after the second run

def call(cmd, limit, env=None):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=limit, env=dict(os.environ, **(env or {})))
    except subprocess.TimeoutExpired:
        return None, "timeout"
    return p, "" if p.returncode == 0 else f"exit {p.returncode}"

def download(url, path):
    for wait in (20, 60, 120, None):
        try:
            urllib.request.urlretrieve(url, path + ".part")
            os.replace(path + ".part", path)
            return ""
        except OSError as e:
            if wait is None or getattr(e, "code", 429) not in (429, 500, 502, 503, 504): return f"download failed: {e}"
            time.sleep(wait)

def judge(inp, hulls):
    p, why = call([sys.executable, os.path.join(here, "../judge.py"), inp, hulls], LIMIT)
    return json.loads(p.stdout.splitlines()[-1]) if not why else {"judge": why}

def decompose(build, binary, inp, obj, env=None):
    if os.path.exists(obj): os.remove(obj)
    p, why = call(["dotnet", os.path.join(build, "ConvexShapeAB.dll"), "decompose", binary, obj], LIMIT + 5, env)
    row = {"status": why, "seconds": LIMIT} if why else json.loads(p.stdout.splitlines()[-1])
    if row["status"] == "Success": row.update(judge(inp, obj))
    return row

def reference(inp, obj):
    if os.path.exists(obj): os.remove(obj)
    V = np.array([[float(x) for x in l.split()[1:4]] for l in open(inp) if l.startswith("v ")])
    D = float(distance.pdist(V[ConvexHull(V, qhull_options="QJ").vertices]).max())
    start = time.perf_counter()
    p, why = call([sys.executable, coacd, inp, obj, repr(0.05 * D), "0", "0", "1"], LIMIT)
    row = {"status": why or "ok", "seconds": time.perf_counter() - start}
    if os.path.exists(obj): row.update(judge(inp, obj))
    return row

def model(shard, uid, turn):
    src, binary, inp = (os.path.join(work, uid + s) for s in (".glb", ".bin", ".in.obj"))
    row = {"model": uid}
    if not os.path.exists(src) and (failed := download(f"https://huggingface.co/datasets/allenai/objaverse/resolve/{REVISION}/glbs/{shard}/{uid}.glb", src)):
        return dict(row, skipped=failed)
    for f in (binary, inp):
        if os.path.exists(f): os.remove(f)
    p, why = call(["dotnet", os.path.join(old, "ConvexShapeAB.dll"), "repair", src, binary, inp], LIMIT)
    if why: return dict(row, skipped="repair " + why)
    row.update(json.loads(p.stdout.splitlines()[-1]))
    if "skipped" in row or os.environ.get("REPAIR_ONLY") == "true" and uid != CANARY[1]: return row
    arms = [("old", old, None), ("new", new, None)]
    if row["tris"] > 50000: arms.append(("nogrid", new, {"G3_SET": "GridProxyTriangleThreshold=0"}))
    for name, build, env in (arms if turn % 2 == 0 else arms[::-1]):
        row[name] = decompose(build, binary, inp, os.path.join(work, f"{uid}.{name}.obj"), env)
    if uid != CANARY[1]: row["coacd"] = reference(inp, os.path.join(work, uid + ".ref.obj"))
    return row

def cube(path, size=1.0, drop=0):
    v = [(x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    open(path, "w").write("".join("v %r %r %r\n" % tuple((c - 0.5) * size + 0.5 for c in p) for p in v) + "".join(f"f {a+1} {b+1} {c+1}\n" for a, b, c in f[:len(f) - drop]))
    return path

os.makedirs(work, exist_ok=True)
with open(out, "w") as rows:
    def put(row):
        rows.write(json.dumps(row) + "\n"); rows.flush()
        print("ROW " + json.dumps(row), flush=True)
    box = cube(os.path.join(work, "cube.obj"))
    put({"planted": {n: judge(box, cube(os.path.join(work, n + ".obj"), s, d)) for n, s, d in (("same", 1.0, 0), ("small", 0.5, 0), ("large", 1.5, 0), ("open", 1.0, 1))}})
    put(dict(model(*CANARY, 0), canary=True))
    chosen = list(enumerate(l.split() for l in open(ids) if l.strip()))[opt["first"]:opt["first"] + opt["count"]]
    for i, (shard, uid) in chosen[opt["shard"]::opt["shards"]]:
        put(dict(model(shard, uid, i // opt["shards"]), index=i))
