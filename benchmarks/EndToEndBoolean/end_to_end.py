# End-to-end booleans on random Thingi10K models as they are in the file, judged without any code of the library. README.md.
#   python3 end_to_end.py plan <data dir> <cases.jsonl> --pairs N [--shard I --shards K] [--max-tris T] [--source thingi10k|objaverse|gso] [--only a,b,c]
#   python3 end_to_end.py fetch <data dir> <cases.jsonl>
#   python3 end_to_end.py run <data dir> <cases.jsonl> <rows.jsonl> [--timeout S] [--meshfix BIN]
#   python3 end_to_end.py canary                       procedural cases with a known answer; exit 1 if the judge or a path is wrong
#   python3 end_to_end.py trace <data dir> <id,id,...>  why a repair is wrong: the models alone, two judges, the repair in several settings
#   python3 end_to_end.py import <data dir> <cases.jsonl>   is every triangle of the files read? against libigl's readers
#   python3 end_to_end.py summary <rows or logs>...
# Nothing of the data is part of the repository; rows hold ids, counts, verdicts and times only.
import argparse, csv, json, math, os, shutil, subprocess, sys, tempfile, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))
import thingi_pairs as tp
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.environ.get("E2E_TOOL", os.path.join(HERE, "bin/Release/net10.0/EndToEndBoolean.dll"))
SEED = 20261222
POSES = [x for x in os.environ.get("E2E_POSES", "").split(",") if x] or ["random", "flush", "near"]
OPS = ["Union", "Intersection", "Difference"]
OURS = ["exact", "pipeline", "pipeline_repair", "repair", "repair_raw"]      # (repair_raw: with MeshRobustRepair.RawInputReference)
ONLY = [x for x in os.environ.get("E2E_PATHS", "").split(",") if x]             # only these paths (empty: all)
WRONG = 0.01          # share of the judged volume (of A u B) on the wrong side: a wrong solid
POINTS = 20000
META_SHARD = "000-077"      # of Objaverse; not the shard of the weekly repair sample (000-000)

def metadata(d):
    fs = {}
    for f in ("geometry_data.csv", "input_summary.csv"):
        tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/{f}", os.path.join(d, f))
        fs[f] = list(csv.DictReader(open(os.path.join(d, f))))
    return {r["file_id"]: r for r in fs["geometry_data.csv"]}, {r["ID"]: r for r in fs["input_summary.csv"]}

def classes(k, g, s):
    r = g.get(k); q = s.get(k)
    if r is None or q is None: return ["no metadata"]
    out = []
    if q["Closed"] != "TRUE": out.append("open")
    if int(r["num_self_intersections"] or 0) > 0: out.append("self-intersecting")
    if q["Edge manifold"] != "TRUE" or q["Vertex manifold"] != "TRUE": out.append("non-manifold")
    if q["No degenerate faces"] != "TRUE" or q["No duplicated faces"] != "TRUE": out.append("degenerate")
    if q["Closed"] == "TRUE" and q["PWN"] != "TRUE": out.append("orientation")
    return out

def plan(d, out, pairs, shard, shards, max_tris, source="thingi10k", only=()):
    files, g, s = {}, {}, {}
    if source == "thingi10k": files = tp.file_list(d); g, s = metadata(d); ids = sorted(files, key=int)
    else: files = web_models(source, max_tris); ids = sorted(files)
    rng = tp.SplitMix64(SEED); rows = []; skipped = 0; n = 0
    while n < pairs:
        pick = []
        while len(pick) < 2:
            k = ids[rng.below(len(ids))]
            nf = int(g[k]["num_faces"]) if k in g and g[k]["num_faces"] else 0
            if nf > max_tris: skipped += 1; continue      # (reported: the share of models left out by size)
            if k not in pick: pick.append(k)
        u = [rng.uniform() for _ in range(6)]
        q = [math.sqrt(1 - u[0]) * math.sin(2 * math.pi * u[1]), math.sqrt(1 - u[0]) * math.cos(2 * math.pi * u[1]),
             math.sqrt(u[0]) * math.sin(2 * math.pi * u[2]), math.sqrt(u[0]) * math.cos(2 * math.pi * u[2])]
        t = [0.6 * (x - 0.5) for x in u[3:]]
        if (len(only) == 0 and n % shards == shard) or (n in only and only.index(n) % shards == shard):
            rows.append({"pair": n, "a": pick[0], "b": pick[1], "q": q, "t": t, "faces": [int(g[k]["num_faces"]) if k in g else -1 for k in pick],
                         "classes": [classes(k, g, s) for k in pick]} if source == "thingi10k" else
                        {"pair": n, "a": pick[0], "b": pick[1], "q": q, "t": t, "faces": [-1, -1], "classes": [[], []], "source": source, "get": [files[k] for k in pick]})
        n += 1
    open(out, "w").write("".join(json.dumps(r) + "\n" for r in rows))
    print(len(rows), "pairs of", len(ids), "files;", skipped, "draws skipped above", max_tris, "triangles, of", skipped + 2 * pairs)

def web_models(source, max_tris):
    """the other two sources, through benchmarks/RealDataModulesThingi/scanned_sets.py: id -> what to download. Their metadata does not say what is defective: the
    column "defects_A/B" of the prepare step does. Only CC-BY and CC0 objects of Objaverse; Google Scanned Objects are CC-BY"""
    ss = scanned_sets()
    if source == "gso": return {ss.safe_id(n): n for n in ss.gso_names()}
    meta, paths = ss.read_json(f"{ss.HF}/metadata/{META_SHARD}.json.gz"), ss.read_json(f"{ss.HF}/object-paths.json.gz")
    return {k: v[0] for k, v in ss.select_objaverse(meta, paths, 100, max_tris).items()}

def scanned_sets():
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "RealDataModulesThingi"))
    import scanned_sets as ss
    return ss

def fetch_web(d, rows):
    ss = scanned_sets(); todo = {r[k]: (r["source"], r["get"][i]) for r in rows for i, k in enumerate("ab")}
    for k, (source, x) in sorted(todo.items()):
        if source == "objaverse": ss.download(f"{ss.HF}/{x}", os.path.join(d, "meshes", k + ".glb")); continue
        z = os.path.join(d, "zips", k + ".zip"); ss.download(f"{ss.FUEL}/{ss.urllib.parse.quote(x, safe='')}.zip", z)
        with ss.zipfile.ZipFile(z) as f: ss.extract_model(f, os.path.join(d, "meshes", k + ".obj"))
        os.remove(z)
    print(len(todo), "models")

def fetch(d, cases):
    if any("get" in r for r in load(cases)): return fetch_web(d, load(cases))
    files = tp.file_list(d); ids = sorted({r[k] for r in load(cases) for k in ("a", "b")})
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k]))), ids))
    print(len(ids), "models")

def load(p): return [json.loads(l) for l in open(p) if l.strip()]

# ---- the judge: libigl's fast winding number and random points; no code of the library

def read_off(p):
    import numpy as np
    with open(p) as f: L = [l for l in f if l.strip() and not l.lstrip().startswith("#")]      # (other tools write comment lines after the header)
    if not L[0].startswith("OFF"): raise ValueError("no OFF header")
    nv, nt = map(int, L[1].split()[:2])
    a = np.array(" ".join(L[2:]).split(), float)[:3 * nv + 4 * nt]
    return a[:3 * nv].reshape(-1, 3), a[3 * nv:].reshape(-1, 4)[:, 1:].astype(np.int64)

def winding(V, F, P):
    import igl, numpy as np
    if len(F) == 0: return np.zeros(len(P))
    return np.asarray(igl.fast_winding_number(V, F.astype(np.int64), P)).ravel()

def volume(V, F):
    import numpy as np
    if len(F) == 0: return 0.0
    c = V.mean(0); a, b, d = V[F[:, 0]] - c, V[F[:, 1]] - c, V[F[:, 2]] - c
    return float(np.einsum("ij,ij->i", a, np.cross(b, d)).sum() / 6)

class Truth:
    """what the two files mean: a point is in the solid where the winding number of the triangles as given is 1 or more (nonzero rule), outside where it is
    0; a mesh whose volume is negative is reversed first. A point whose winding number is not within 0.15 of an integer, or is negative, is not judged:
    the file does not say (a hole near it, flipped triangles)."""
    def __init__(self, A, B, seed=1, points=POINTS):
        import numpy as np
        rng = np.random.default_rng(seed)
        P, self.info = [], {}
        for V, F in (A, B):                       # uniform in both boxes, so that each solid gets its points
            U = V[np.unique(F)]; lo, hi = U.min(0), U.max(0); e = 0.02 * (hi - lo).max()
            P.append(rng.uniform(lo - e, hi + e, (points // 2, 3)))
        self.P = np.vstack(P); inside, sure = [], []
        for n, (V, F) in zip("AB", (A, B)):
            if volume(V, F) < 0: F = F[:, ::-1]; self.info["reversed_" + n] = True
            w = winding(V, F, self.P); r = np.round(w)
            sure.append((abs(w - r) <= 0.15) & (r >= 0)); inside.append(r >= 1)
            self.info["unsure_" + n] = round(float((~sure[-1]).mean()), 4); self.info["fill_" + n] = round(float(inside[-1].mean()), 4)
        self.sure = sure[0] & sure[1]; a, b = inside
        self.op = {"Union": a | b, "Intersection": a & b, "Difference": a & ~b}
        self.size = int((self.sure & (a | b)).sum())
        self.info.update(judged=round(float(self.sure.mean()), 4), size=self.size)
    def wrong(self, op, V, F):
        import numpy as np
        w = winding(V, F, self.P); r = np.round(w) >= 1
        bad = self.sure & (r != self.op[op])
        return float(bad.sum()) / max(self.size, 1)

# ---- the paths

def ours(work, path, timeout):
    try:
        q = subprocess.run(["dotnet", TOOL, "run", work, path], capture_output=True, text=True, timeout=timeout)
        return json.loads(q.stdout.strip().splitlines()[-1]) if q.returncode == 0 and q.stdout.strip() else {o: {"status": "crash", "why": q.stderr[-200:]} for o in OPS}
    except subprocess.TimeoutExpired:
        return {o: {"status": "timeout"} for o in OPS}

MANIFOLD = r'''
import sys, json, time, os
sys.path.insert(0, sys.argv[3])
import numpy as np, manifold3d as m3, end_to_end as e
work, src, name = sys.argv[1], sys.argv[2], sys.argv[4]
row, M = {}, []
t = time.time()
for n in "AB":
    V, F = e.read_off(os.path.join(work, src % n))
    mesh = m3.Mesh64(vert_properties=V, tri_verts=F.astype(np.uint64)); mesh.merge()
    try: m = m3.Manifold(mesh)
    except m3.ManifoldError as x: row["input_" + n] = str(x); M = None; break      # (manifold3d 3.x raises for an input it refuses)
    row["input_" + n] = str(m.status()); M.append(m)
load_ms = (time.time() - t) * 1000
ok = M is not None and all(m.status() == m3.Error.NoError and not m.is_empty() for m in M)
for op in e.OPS:
    if not ok: row[op] = {"status": "refused", "why": "input"}; continue
    t = time.time()
    r = M[0] + M[1] if op == "Union" else M[0] ^ M[1] if op == "Intersection" else M[0] - M[1]
    g = r.to_mesh64(); row[op] = {"status": "ok" if r.status() == m3.Error.NoError else "refused", "clean": True, "ms": round((time.time() - t) * 1000 + load_ms / 3)}
    V, F = np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts)
    with open(os.path.join(work, name + "_" + op + ".off"), "w") as f:
        f.write("OFF\n%d %d 0\n" % (len(V), len(F))); f.writelines("%r %r %r\n" % tuple(map(float, v)) for v in V); f.writelines("3 %d %d %d\n" % tuple(t) for t in F)
print(json.dumps(row))
'''

def manifold(work, name, src, timeout):
    try:
        q = subprocess.run([sys.executable, "-c", MANIFOLD, work, src, HERE, name], capture_output=True, text=True, timeout=timeout)
        return json.loads(q.stdout.strip().splitlines()[-1]) if q.returncode == 0 else {o: {"status": "crash", "why": q.stderr[-200:]} for o in OPS}
    except subprocess.TimeoutExpired:
        return {o: {"status": "timeout"} for o in OPS}

def meshfix(work, binary, timeout):
    t = time.time(); r = {}
    for n in "AB":
        try: subprocess.run([binary, os.path.join(work, n + ".off"), os.path.join(work, n + "_fixed.off")], capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired: return {o: {"status": "timeout"} for o in OPS}
        if not os.path.exists(os.path.join(work, n + "_fixed.off")): return {o: {"status": "refused", "why": "meshfix"} for o in OPS}
    ms = round((time.time() - t) * 1000)
    r = manifold(work, "meshfix_manifold", "%s_fixed.off", timeout); r["repair_ms"] = ms
    return r

def case(A, B, pose, q, t, timeout, fix):
    """one pair in one pose: every path, every operation, judged"""
    work = tempfile.mkdtemp(prefix="e2e")
    try:
        row = {"pose": pose}
        p = subprocess.run(["dotnet", TOOL, "prepare", A, B, work, pose] + [repr(x) for x in q + t], capture_output=True, text=True, timeout=timeout)
        if p.returncode or not p.stdout.strip(): row["prepare"] = "crash " + p.stderr[-200:]; return row
        row["prepare"] = json.loads(p.stdout.strip().splitlines()[-1])
        if "read" in row["prepare"]: return row
        truth = Truth(read_off(os.path.join(work, "A.off")), read_off(os.path.join(work, "B.off"))); row["truth"] = truth.info
        paths = {x: ours(work, x, timeout) for x in OURS if not ONLY or x in ONLY}
        if not ONLY: paths["manifold"] = manifold(work, "manifold", "%s.off", timeout)
        if fix and not ONLY: paths["meshfix_manifold"] = meshfix(work, fix, timeout)
        if ONLY: pass
        elif os.path.exists(os.path.join(work, "A_repaired.off")): paths["repair_manifold"] = manifold(work, "repair_manifold", "%s_repaired.off", timeout)
        else: paths["repair_manifold"] = {o: {"status": paths["repair"].get(o, {}).get("status", "refused"), "why": "repair"} for o in OPS}
        files = [os.path.join(work, f"{x}_{o}.off") for x in paths for o in OPS if paths[x].get(o, {}).get("status") == "ok" and os.path.exists(os.path.join(work, f"{x}_{o}.off"))]      # (a killed process leaves half a file)
        chk = {}
        if files:
            try:
                q = subprocess.run(["dotnet", TOOL, "check"] + files, capture_output=True, text=True, timeout=2 * timeout)
                chk = {j["file"]: j for j in map(json.loads, q.stdout.strip().splitlines())}
            except subprocess.TimeoutExpired: pass
        for f in files:
            n = os.path.basename(f)[:-4]; x, o = n.rsplit("_", 1)
            V, F = read_off(f); r = paths[x][o]
            r["wrong"] = round(truth.wrong(o, V, F), 5); r["tris"] = len(F); r["defects"] = chk.get(n, {}).get("defects", "not checked")
            if "crossing" in chk.get(n, {}): r["crossing"] = chk[n]["crossing"]
        row["paths"] = paths
        return row
    finally:
        shutil.rmtree(work, ignore_errors=True)

def verdict(r):
    """right: an answer the caller can use; refused: the path says no; flagged: a result that its own flag calls not clean; silent: reported as good, and it
    is the wrong solid or not a valid solid (open, non-manifold, crossing itself; tiny triangles alone are not counted, and neither is a solid that only touches
    itself along an edge or at a vertex, see touching)"""
    st = r.get("status")
    if st != "ok": return "refused" if st == "refused" else st or "crash"
    d = r.get("defects", "")
    bad = "wrong solid" if r.get("wrong", 0) > WRONG else ""
    if not bad and d not in ("", "empty"):
        rest = [x for x in d.replace(";", ",").split(",") if x.strip() and "degenerate" not in x and not (r.get("crossing") == 0 and "self-intersections" in x)]
        if rest: bad = "invalid"
    if not bad: return "right"
    return ("silent: " if r.get("clean", True) else "flagged: ") + bad

def touching(r): return verdict(r) == "right" and r.get("crossing") == 0

def doubted(r):
    """right by both judges, but the path itself calls its result not clean: a caller who asks for the flag, as the README of the library does, throws it away"""
    return verdict(r) == "right" and not r.get("clean", True)

def run(d, cases, out, timeout, fix):
    done = {(r["pair"], r["pose"]) for r in load(out)} if os.path.exists(out) else set()
    names = {f.split(".")[0]: os.path.join(d, "meshes", f) for f in os.listdir(os.path.join(d, "meshes"))}
    with open(out, "a") as w:
        for c in load(cases):
            for pose in POSES:
                if (c["pair"], pose) in done: continue
                t0 = time.time()
                try: r = case(names[c["a"]], names[c["b"]], pose, c["q"], c["t"], timeout, fix)
                except Exception as e: r = {"pose": pose, "error": repr(e)[:300]}
                r.update({k: c[k] for k in ("pair", "a", "b", "faces", "classes", "source") if k in c}); r["case_s"] = round(time.time() - t0, 1)
                s = json.dumps(r); w.write(s + "\n"); w.flush(); print("row| " + s, flush=True)

def parity(V, F, P, seed=3):
    """inside by the parity of the crossings of a ray (the majority of three directions): needs no orientation, so it judges files with flipped triangles"""
    import numpy as np
    T = V[F]; rng = np.random.default_rng(seed); votes = np.zeros(len(P), int)
    for _ in range(3):
        d = rng.normal(size=3); d /= np.linalg.norm(d); e1, e2 = T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]; h = np.cross(d, e2); a = (e1 * h).sum(1); a = np.where(a == 0, np.inf, a)
        for i, p in enumerate(P):
            s = p - T[:, 0]; u = (s * h).sum(1) / a; q = np.cross(s, e1); v = (q @ d) / a; t = (e2 * q).sum(1) / a
            votes[i] += int(((u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)).sum()) & 1
    return votes >= 2

def trace(d, ids, points=4000):
    """models alone: the winding numbers of the file, the solid by winding and by parity, and what the repair in some settings makes of them"""
    import numpy as np
    files = tp.file_list(d)
    for k in ids:
        f = os.path.join(d, "meshes", os.path.basename(files[k])); tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", f)
        w = tempfile.mkdtemp(prefix="trace"); print("trace|", k, flush=True)
        q = subprocess.run(["dotnet", TOOL, "trace", f, w], capture_output=True, text=True); print(q.stdout, q.stderr[-500:])
        V, F = read_off(os.path.join(w, "in.off")); lo, hi = V.min(0), V.max(0); P = np.random.default_rng(1).uniform(lo, hi, (points, 3))
        g = winding(V, F, P); par = parity(V, F, P); r = np.round(g)
        print("winding histogram", dict(Counter(np.round(g, 1).tolist()).most_common(12)), "solid by winding", round(float((r >= 1).mean()), 4), "by |winding|", round(float((abs(r) >= 1).mean()), 4), "by parity", round(float(par.mean()), 4))
        for n in ("default", "raw_reference", "check_inside_out", "no_pass_through", "no_exact"):
            if os.path.exists(os.path.join(w, n + ".off")):
                x = np.round(winding(*read_off(os.path.join(w, n + ".off")), P)) >= 1
                print(n, "solid", round(float(x.mean()), 4), "differs from winding", round(float((x != (r >= 1)).mean()), 4), "from parity", round(float((x != par).mean()), 4))
        shutil.rmtree(w, ignore_errors=True)

# ---- canary: cases with a known answer

def distinct(V, F):
    """the triangles of a mesh as a set: the positions of the corners in single precision, in any order; without those of no area"""
    import numpy as np
    C = V.astype(np.float32).astype(float) + 0.0; T = C[F]; area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    return {tuple(sorted(map(tuple, t.tolist()))): x for t, x in zip(T, area) if x > 0}

def import_check(d, cases):
    """does the library read what is in the file? Against libigl's readers: distinct triangles that one of the two does not have, and their share of the area"""
    import igl, numpy as np
    names = {f.split(".")[0]: os.path.join(d, "meshes", f) for f in os.listdir(os.path.join(d, "meshes"))}
    n = Counter()
    for k in sorted({r[x] for r in load(cases) for x in "ab"}):
        w = tempfile.mkdtemp(prefix="read"); o = os.path.join(w, "o.off"); r = {"id": k, "ext": names[k].rsplit(".", 1)[-1]}
        try:
            q = subprocess.run(["dotnet", TOOL, "read", names[k], o], capture_output=True, text=True, timeout=300); r.update(json.loads(q.stdout.strip().splitlines()[-1]))
            x = igl.read_triangle_mesh(names[k]); V, F = np.asarray(x[0], float), np.asarray(x[1]); r["raw"] = len(F)
            A, B = distinct(V, F), distinct(*read_off(o)); total = sum(A.values()) or 1.0
            r.update(distinct_raw=len(A), distinct=len(B), missing=len(A.keys() - B.keys()), missing_area=round(sum(A[t] for t in A.keys() - B.keys()) / total, 6), extra=len(B.keys() - A.keys()), extra_area=round(sum(B[t] for t in B.keys() - A.keys()) / total, 6))
            n["same" if r["missing"] == r["extra"] == 0 else "differs"] += 1
        except Exception as e: r["error"] = repr(e)[:200]; n["error"] += 1
        shutil.rmtree(w, ignore_errors=True)
        if r.get("missing", 1) or r.get("extra", 1) or r["raw"] != r["tris"]: print("import| " + json.dumps(r), flush=True)
    print("import check:", dict(n))

def box(lo, hi):
    import itertools
    V = [[(lo, hi)[i][k] for k, i in enumerate(p)] for p in itertools.product((0, 1), repeat=3)]
    F = [[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]]
    return V, F

def write_off(p, V, F):
    with open(p, "w") as f:
        f.write(f"OFF\n{len(V)} {len(F)} 0\n" + "".join("%r %r %r\n" % tuple(map(float, v)) for v in V) + "".join("3 %d %d %d\n" % tuple(t) for t in F))

def canary(fix=None):
    import numpy as np
    d = tempfile.mkdtemp(prefix="canary"); bad = []
    def join(*ms):
        V, F = [], []
        for v, f in ms: F += [[i + len(V) for i in t] for t in f]; V += v
        return V, F
    clean = box((0, 0, 0), (1, 1, 1))
    two = join(box((0, 0, 0), (1, 1, 1)), box((0.5, 0.2, 0.2), (1.6, 0.8, 0.8)))         # two overlapping shells in one file
    hole = (clean[0], clean[1][1:])                                                       # one triangle missing
    inv = (clean[0], [t[::-1] for t in clean[1]])                                         # inside-out
    for n, m in (("clean", clean), ("two", two), ("hole", hole), ("inv", inv)): write_off(os.path.join(d, n + ".off"), *m)
    q, t = [0.1, 0.2, 0.3, math.sqrt(1 - 0.14)], [0.21, 0.13, 0.17]
    for n in ("clean", "two", "hole", "inv"):
        for pose in POSES:
            r = case(os.path.join(d, n + ".off"), os.path.join(d, "clean.off"), pose, q, t, 120, fix)
            v = {p: [verdict(r["paths"][p][o]) for o in OPS] for p in r["paths"]}
            print("canary", n, pose, json.dumps(v), json.dumps(r["truth"]))
            for p in r["paths"]:
                why = r["paths"][p][OPS[0]].get("why", "")
                if "crash" in v[p]: print("canary crash", p, why)
            if v["repair"] != ["right"] * 3: bad.append(f"{n} {pose}: repair {v['repair']}")
            if n == "clean" and any(x != ["right"] * 3 for x in v.values()): bad.append(f"clean {pose}: {v}")
    # a touch is no crossing: two cubes with a common edge are right on every path of ours and marked as touching; two overlapping shells handed on as they are cross
    edge = box((1, 1, 0), (2, 2, 1)); write_off(os.path.join(d, "edge.off"), *join(clean, edge))
    for f in ("edge", "two"):
        j = json.loads(subprocess.run(["dotnet", TOOL, "check", os.path.join(d, f + ".off")], capture_output=True, text=True).stdout)
        print("canary check", f, j)
        if ("self-intersections" not in j["defects"]) or (j["crossing"] == 0) != (f == "edge"): bad.append(f"touch or crossing: {j}")
    # the judge must see a wrong solid: A alone given as the union, and A u B given as the difference; and a known volume
    A, B = (tuple(map(np.array, box((0, 0, 0), (1, 1, 1)))), tuple(map(np.array, box((0.5, 0.5, 0.5), (1.5, 1.5, 1.5)))))
    T = Truth(A, B)
    w = [T.wrong("Union", *A), T.wrong("Difference", *A), T.wrong("Intersection", *A)]     # of the volume 1.875: 0.875, 0.125, 0.875
    print("canary judge", w)
    if not (0.4 < w[0] and 0.05 < w[1] and 0.4 < w[2]): bad.append(f"judge {w}")
    print("CANARY", "FAILED " + "; ".join(bad) if bad else "ok")
    shutil.rmtree(d, ignore_errors=True)
    return 1 if bad else 0

# ---- summary

def wilson(k, n):
    if n == 0: return (0, 0)
    z = 1.96; p = k / n; c = (p + z * z / (2 * n)) / (1 + z * z / n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (100 * (c - h), 100 * (c + h))

def rows_of(files):
    out = {}
    for f in files:
        for l in open(f, errors="replace"):
            i = l.find("row| "); l = l[i + 5:] if i >= 0 else l
            if l.lstrip().startswith("{"):
                try: r = json.loads(l)
                except ValueError: continue
                if "pose" in r: out[(r["pair"], r["pose"])] = r
    return [out[k] for k in sorted(out)]

def summary(files):
    rows = rows_of(files)
    print(len(rows), "rows,", len({r["pair"] for r in rows}), "pairs; errors:", Counter(r["error"][:60] for r in rows if "error" in r), "; unreadable:", sum("read" in r.get("prepare", {}) for r in rows if isinstance(r.get("prepare"), dict)))
    bad = lambda r: any(r["classes"]) if "source" not in r else any(r["prepare"].get(k) for k in ("defects_A", "defects_B"))
    groups = {"all": lambda r: True, "both files clean": lambda r: not bad(r), "at least one defective": bad,
              "at least one open": lambda r: any("open" in c for c in r["classes"]),
              "self-intersecting, none open": lambda r: any("self-intersecting" in c for c in r["classes"]) and not any("open" in c for c in r["classes"])}
    for pose in ["all"] + POSES:
        for g, f in groups.items():
            sel = [r for r in rows if (pose == "all" or r["pose"] == pose) and f(r) and "paths" in r]
            if not sel: continue
            print(f"\n## pose {pose}, {g}: {len(sel)} rows")
            print("| path | operations | right % | of these, touching itself | of these, flagged not clean by the path | pairs with all right % | and none flagged % | refused | timeout/crash | flagged | silent wrong solid | silent invalid | median s | p95 s |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
            for p in OURS + ["repair_manifold", "manifold", "meshfix_manifold"]:
                v = Counter(); ms = []; allright = 0; n = 0; touch = 0; doubt = 0; sure = 0
                for r in sel:
                    if p not in r["paths"]: continue
                    x = r["paths"][p]; vs = [verdict(x.get(o, {})) for o in OPS]; v.update(vs); n += 1; touch += sum(touching(x.get(o, {})) for o in OPS); allright += vs == ["right"] * 3
                    dn = sum(doubted(x.get(o, {})) for o in OPS); doubt += dn; sure += vs == ["right"] * 3 and dn == 0
                    if all("ms" in x.get(o, {}) for o in OPS): ms.append((x.get("repair_ms", 0) + sum(x[o]["ms"] for o in OPS)) / 1000)
                t = sum(v.values()); ms.sort()
                if t == 0: continue
                fl = sum(c for k, c in v.items() if k.startswith("flagged"))
                lo, hi = wilson(allright, n)
                print(f"| {p} | {t} | {100 * v['right'] / t:.1f} | {touch} | {doubt} | {100 * allright / n:.1f} ({lo:.0f} to {hi:.0f}) | {100 * sure / n:.1f} | {v['refused']} | {v['timeout'] + v['crash']} | {fl} | {v['silent: wrong solid']} | {v['silent: invalid']} | {ms[len(ms) // 2] if ms else 0:.2f} | {ms[int(0.95 * len(ms))] if ms else 0:.2f} |")
    print("\n## every silent result of our paths")
    for r in rows:
        for p in OURS:
            for o in OPS:
                x = r.get("paths", {}).get(p, {}).get(o, {})
                if verdict(x).startswith("silent"): print(p, r["pose"], o, r["a"], r["b"], r["classes"], "wrong", x.get("wrong"), "|", x.get("defects"), "|", r["paths"][p].get("repair_A"), r["paths"][p].get("repair_B"), r["truth"])

if __name__ == "__main__":
    q = argparse.ArgumentParser(); q.add_argument("cmd"); q.add_argument("args", nargs="*")
    q.add_argument("--pairs", type=int, default=5); q.add_argument("--shard", type=int, default=0); q.add_argument("--shards", type=int, default=1)
    q.add_argument("--max-tris", type=int, default=200000); q.add_argument("--timeout", type=int, default=120); q.add_argument("--meshfix", default="")
    q.add_argument("--only", default="", help="only these pair numbers (a,b,c) of the seeded order; --pairs must reach them")
    q.add_argument("--source", choices=["thingi10k", "objaverse", "gso"], default="thingi10k")
    a = q.parse_args()
    if a.cmd == "plan": plan(a.args[0], a.args[1], a.pairs, a.shard, a.shards, a.max_tris, a.source, [int(x) for x in a.only.split(",") if x])
    elif a.cmd == "fetch": fetch(*a.args)
    elif a.cmd == "run": run(a.args[0], a.args[1], a.args[2], a.timeout, a.meshfix)
    elif a.cmd == "canary": sys.exit(canary(a.meshfix or None))
    elif a.cmd == "import": import_check(*a.args)
    elif a.cmd == "trace": trace(a.args[0], a.args[1].split(","))
    elif a.cmd == "summary": summary(a.args)
    else: sys.exit("unknown command")
