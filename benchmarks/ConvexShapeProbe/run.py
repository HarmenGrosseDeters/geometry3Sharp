#!/usr/bin/env python3
# run.py <ids file of "shard uid"> <work folder> <rows.jsonl> [--first N] [--count N] [--timeout S]: ours and CoACD 1.0.14 (black box) on each web model, both judged by judge.py.
import json, os, subprocess, sys, time, urllib.request
import numpy as np
here = os.path.dirname(os.path.abspath(__file__))
REVISION = "556637099bf4fa79ea7b239d0d9c328b8a2e9ac8"
coacd = os.path.join(here, "../ConvexDecompositionBenchmark/run_coacd.py")
dll = os.path.join(here, "bin/Release/net10.0/ConvexShapeProbe.dll")
ids, work, out = sys.argv[1:4]
limit = float(sys.argv[sys.argv.index("--timeout") + 1]) if "--timeout" in sys.argv else 120

def call(cmd):
    start = time.perf_counter()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=limit)
    except subprocess.TimeoutExpired:
        return None, "timeout", limit
    return p, "" if p.returncode == 0 else f"exit {p.returncode}", time.perf_counter() - start

def judge(inp, hulls):
    p, why, _ = call([sys.executable, os.path.join(here, "judge.py"), inp, hulls])
    return json.loads(p.stdout.splitlines()[-1]) if not why else {"judge": why}

def cube(path):
    v = [(x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    open(path, "w").write("".join(f"v {a} {b} {c}\n" for a,b,c in v) + "".join(f"f {a+1} {b+1} {c+1}\n" for a,b,c in f))

def planted():
    """the judge on wrong decompositions of the cube: one too small, one too large, one with a triangle missing"""
    lines = open(os.path.join(work, "canary.obj")).read().splitlines()
    out = []
    for name, size, drop in (("small", 0.5, 0), ("large", 1.5, 0), ("open", 1.0, 1)):
        path = os.path.join(work, name + ".obj")
        scaled = ["v " + " ".join(repr((float(x) - 0.5) * size + 0.5) for x in l.split()[1:]) if l.startswith("v ") else l for l in lines]
        open(path, "w").write("\n".join(scaled[:len(scaled) - drop]) + "\n")
        out.append(judge(os.path.join(work, "canary.obj"), path))
    return out

first, count = (int(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else v for k, v in (("--first", 0), ("--count", 10 ** 6)))
os.makedirs(work, exist_ok=True)
cube(os.path.join(work, "canary.obj"))
with open(out, "w") as rows:
    chosen = [l for l in open(ids).read().split("\n") if l.strip()][first:first + count]
    for line in ["canary canary"] + chosen:
        shard, uid = line.split()
        src = os.path.join(work, "canary.obj" if uid == "canary" else uid + ".glb")
        if not os.path.exists(src):
            urllib.request.urlretrieve(f"https://huggingface.co/datasets/allenai/objaverse/resolve/{REVISION}/glbs/{shard}/{uid}.glb", src)
        inp, ours, ref = (os.path.join(work, uid + s) for s in (".in.obj", ".ours.obj", ".ref.obj"))
        for f in (inp, ours, ref):
            if os.path.exists(f): os.remove(f)
        row = {"model": uid}
        p, why, seconds = call(["dotnet", dll, src, inp, ours])
        row["ours"] = {"status": why, "seconds": seconds} if why else json.loads(p.stdout.splitlines()[-1])
        if os.path.exists(ours): row["ours"].update(judge(inp, ours))
        if os.path.exists(inp):
            V = np.array([[float(x) for x in l.split()[1:4]] for l in open(inp) if l.startswith("v ")])
            from scipy.spatial import ConvexHull, distance
            D = float(distance.pdist(V[ConvexHull(V, qhull_options="QJ").vertices]).max())
            p, why, seconds = call([sys.executable, coacd, inp, ref, repr(0.05 * D), "0", "0", "1"])
            row["coacd"] = {"status": why or "ok", "seconds": seconds}
            if os.path.exists(ref): row["coacd"].update(judge(inp, ref))
        if uid == "canary": row["planted"] = planted()
        rows.write(json.dumps(row) + "\n"); rows.flush()
        print(uid[:8], json.dumps({k: v for k, v in row.items() if k != "model"}), flush=True)
