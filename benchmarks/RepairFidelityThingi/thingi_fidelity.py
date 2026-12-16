# Repair fidelity on Thingi10K, measured by Program.cs (RepairFidelityThingi). Nothing of the data is part of the repository: the models are
# fetched at run time into a directory outside it; the rows hold ids, sizes, verdicts and ratios only, and every row is also printed to the job log
# as "row| <json>" (the artifact blob host is blocked for the coordinator; `summary` reads saved logs as well as rows files).
#
#   python3 thingi_fidelity.py plan <cases.jsonl> [--count N] [--max-tris T] [--mode on|off] [--shard I --shards K] [--ids a,b,c]
#           the models of benchmarks/BooleanComparison/thingi-pairs/selfint_models.csv (the metadata's 4524 self-intersecting; 4476 up to 1M triangles)
#           with at most T triangles (default 1000000) in a SplitMix64 order (seed 20261211; a prefix does not depend on N; N=0: all), shard I of K (round robin)
#   python3 thingi_fidelity.py fetch <dir> <cases.jsonl>     the models of the cases -> <dir>/meshes (huggingface)
#   python3 thingi_fidelity.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--budget S] [--tool RepairFidelityThingi.dll]
#           one process per case, resumes; a case over the timeout gets the verdict "timeout"; budget = seconds per sampled measure inside the case
#   python3 thingi_fidelity.py summary <file>...             outlier rates and the worst cases (files: rows jsonl or job logs with "row| " lines)
import argparse, json, math, os, re, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))   # (also under python3 -I)
import thingi_pairs as tp
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SEED = 20261211
MAX_TRIS = 1000000

def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def plan(out, count, max_tris, mode, shard, shards, ids=None):
    tris = {k: n for k, n, _ in tp.read_selfint()}
    pool = seeded([k for k in tris if tris[k] <= max_tris], SEED)
    if ids:      # (a list of models: all of them, in the order given, whatever count and max_tris say)
        unknown = [k for k in ids if k not in tris]
        if unknown:
            sys.exit(f"ids not in selfint_models.csv: {unknown}")
        pool = list(ids)
    if count > 0:
        pool = pool[:count]
    cases = [{"case": f"{k}-{mode}", "id": k, "mode": mode, "tris": tris[k]} for k in pool[shard::shards]]
    with open(out, "w") as w:
        for c in cases:
            w.write(json.dumps(c) + "\n")
    print(len(cases), "cases")

def load_cases(p):
    with open(p) as f:
        return [json.loads(l) for l in f if l.strip()]

def outside_repository(d):
    d, r = os.path.realpath(d), os.path.realpath(ROOT)
    try:
        return os.path.commonpath([d, r]) != r
    except ValueError:
        return True

def fetch(d, cases):
    if not outside_repository(d):
        sys.exit(f"fetch: {d} is inside the repository {ROOT}; use a directory outside it (models are never committed)")
    os.makedirs(d, exist_ok=True)
    files = tp.file_list(d)
    ids = sorted({c["id"] for c in load_cases(cases)}, key=int)
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k]))), ids))
    print(len(ids), "models fetched")

def mesh_path(d, k):
    m = os.path.join(d, "meshes")
    for n in os.listdir(m):
        if n.split(".")[0] == k:
            return os.path.join(m, n)
    raise FileNotFoundError(k)

def load_rows(paths):
    rows = []
    for p in paths:
        with open(p, errors="replace") as f:
            for l in f:
                l = l.strip()
                i = l.find("row| ")
                if i >= 0:
                    l = l[i + 5:]
                if l.startswith("{") and l.endswith("}"):
                    try:
                        rows.append(json.loads(l))
                    except ValueError:
                        pass
    return rows

def run(cases, d, out, timeout, budget, tool, probe=False, meshfix=None, ftetwild=None):
    done = {r["case"] for r in load_rows([out])} if os.path.exists(out) else set()
    for c in load_cases(cases):
        if c["case"] in done:
            continue
        t0 = time.time()
        try:
            p = subprocess.run(["dotnet", tool, mesh_path(d, c["id"]), c["mode"], str(budget)] + (["probe"] if probe else []), capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            if p.returncode != 0 or not got:
                got = [{"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or ""))[-200:]}]   # (no local paths in logs)
        except subprocess.TimeoutExpired as e:
            got = [{"verdict": "timeout", "timeout_s": timeout}]
            # the tool's stderr marker after Apply() (bytes or str on a timeout): a timeout with a marker is a slow measure, one without it a slow Apply()
            err = e.stderr.decode("utf-8", "replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
            m = re.search(r"apply_done ms=(\d+)", err)
            if m:
                got[0]["apply_done_ms"] = int(m.group(1))
            got[0]["apply_done"] = bool(m)
            stages = re.findall(r"measure_stage (\w+) t_ms=(\d+)", err)
            if stages:
                got[0]["last_measure_stage"], got[0]["last_measure_stage_ms"] = stages[-1][0], int(stages[-1][1])
        r = got[0]
        r.update({"case": c["case"], "id": c["id"], "mode": c["mode"], "tris_in": r.get("tris_in", c["tris"]), "wall_s": round(time.time() - t0, 1)})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)
        if meshfix and not probe:
            run_external(c, d, out, timeout, budget, tool, meshfix)
        if ftetwild and not probe:
            run_ftetwild(c, d, out, timeout, budget, tool, ftetwild)

def run_external(c, d, out, timeout, budget, tool, binary):
    """the external repair (a black box: built and run only) on the same model, then the same measures of its result by `tool compare`; one row, case <case>-meshfix"""
    src = mesh_path(d, c["id"])
    dst = os.path.join(d, f"{c['id']}_fixed.off")
    t0 = time.time()
    r = {"case": c["case"] + "-meshfix", "id": c["id"], "tool": "meshfix", "mode": c["mode"], "tris_in": c["tris"]}
    try:
        p = subprocess.run([binary, src, dst], capture_output=True, text=True, timeout=timeout, cwd=d)
        r["tool_ms"] = round((time.time() - t0) * 1000)
        if p.returncode != 0 or not os.path.exists(dst):
            r.update({"verdict": "tool failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or p.stdout or ""))[-200:]})
        else:
            q = subprocess.run(["dotnet", tool, src, "compare", dst, str(budget), "meshfix"], capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in q.stdout.splitlines() if l.startswith("{")]
            if got:
                keep = {k: r[k] for k in ("case", "tool_ms", "mode")}
                r.update(got[0]); r.update(keep)
            else:
                r.update({"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (q.stderr or ""))[-200:]})
    except subprocess.TimeoutExpired:
        r.update({"verdict": "timeout", "timeout_s": timeout})
    finally:
        if os.path.exists(dst):
            os.remove(dst)
    r["wall_s"] = round(time.time() - t0, 1)
    with open(out, "a") as f:
        f.write(json.dumps(r) + "\n")
    print("row| " + json.dumps(r), flush=True)

def msh_surface(msh_path, off_path):
    """the boundary surface of a tetrahedral mesh in Gmsh MSH 2.x ASCII (type 4 elements = tets): the faces that occur once, oriented outward by the tet
    (python, no third-party code); written as OFF over the vertices it uses. Returns (tets, surface triangles)"""
    nodes, tets = {}, []
    with open(msh_path, errors="replace") as f:
        mode = None
        for line in f:
            line = line.strip()
            if line.startswith("$"):
                mode = line[1:]
                continue
            if mode == "MeshFormat":
                if not line.startswith("2"):
                    raise ValueError("unsupported msh version " + line.split()[0])
                mode = "MeshFormatDone"
            elif mode == "Nodes":
                parts = line.split()
                if len(parts) == 4:
                    nodes[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
            elif mode == "Elements":
                parts = line.split()
                if len(parts) >= 7 and parts[1] == "4":
                    ntags = int(parts[2])
                    tets.append(tuple(int(x) for x in parts[3 + ntags:7 + ntags]))
    faces = {}
    for (a, b, c, d) in tets:
        pa, pb, pc, pd = nodes[a], nodes[b], nodes[c], nodes[d]
        u = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]); v = (pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]); w = (pd[0] - pa[0], pd[1] - pa[1], pd[2] - pa[2])
        det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0])
        if det < 0:
            b, c = c, b
        for f in ((a, c, b), (a, b, d), (a, d, c), (b, c, d)):
            k = tuple(sorted(f))
            if k in faces:
                faces[k] = None
            else:
                faces[k] = f
    tris = [f for f in faces.values() if f is not None]
    used = {}
    for t in tris:
        for x in t:
            used.setdefault(x, len(used))
    with open(off_path, "w") as o:
        o.write(f"OFF\n{len(used)} {len(tris)} 0\n")
        inv = sorted(used, key=used.get)
        for x in inv:
            p = nodes[x]
            o.write(f"{p[0]!r} {p[1]!r} {p[2]!r}\n")
        for t in tris:
            o.write(f"3 {used[t[0]]} {used[t[1]]} {used[t[2]]}\n")
    return len(tets), len(tris)

def run_ftetwild(c, d, out, timeout, budget, tool, binary):
    """fTetWild (MPL-2.0, a black box: built from the pinned upstream commit and run only) on the same model: the surface of its tetrahedralization, then the same measures by
    `tool compare`; one row, case <case>-ftetwild. tool_ms is the fTetWild process only (not the surface extraction)"""
    src = mesh_path(d, c["id"])
    base = os.path.join(d, f"{c['id']}_ftw")
    dst = base + "_surface.off"
    t0 = time.time()
    r = {"case": c["case"] + "-ftetwild", "id": c["id"], "tool": "ftetwild", "mode": c["mode"], "tris_in": c["tris"]}
    try:
        t1 = time.time()
        p = subprocess.run([binary, "-i", src, "-o", base + ".msh", "--no-binary", "--level", "6"], capture_output=True, text=True, timeout=timeout, cwd=d)
        r["tool_ms"] = round((time.time() - t1) * 1000)
        msh = next((x for x in (base + ".msh", base + ".msh.msh") if os.path.exists(x)), None)
        if p.returncode != 0 or msh is None:
            r.update({"verdict": "tool failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or p.stdout or "no output"))[-200:]})
        else:
            try:
                r["tets"], r["surface_tris"] = msh_surface(msh, dst)
            except Exception as e:
                r.update({"verdict": "tool failed", "error": ("surface: " + str(e))[:200]})
            else:
                q = subprocess.run(["dotnet", tool, src, "compare", dst, str(budget), "ftetwild"], capture_output=True, text=True, timeout=timeout)
                got = [json.loads(l) for l in q.stdout.splitlines() if l.startswith("{")]
                if got:
                    keep = {k: r[k] for k in ("case", "tool_ms", "mode", "tets", "surface_tris")}
                    r.update(got[0]); r.update(keep)
                else:
                    r.update({"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (q.stderr or ""))[-200:]})
    except subprocess.TimeoutExpired:
        r.update({"verdict": "timeout", "timeout_s": timeout})
    finally:
        for x in (dst, base + ".msh", base + ".msh.msh"):
            if os.path.exists(x):
                os.remove(x)
    r["wall_s"] = round(time.time() - t0, 1)
    with open(out, "a") as f:
        f.write(json.dumps(r) + "\n")
    print("row| " + json.dumps(r), flush=True)

def ftetwild_canary(binary, work):
    """the canary of the fTetWild runs: a procedural icosphere (closed, manifold, no self-intersection) through the same path; the surface must be closed and its volume within 2 % of the
    input's own (the signed volume of the icosphere faces, 4.1527; the analytic sphere is 4.1888). The run is invalid if this fails"""
    import itertools
    phi = (1 + 5 ** 0.5) / 2
    v = [(-1, phi, 0), (1, phi, 0), (-1, -phi, 0), (1, -phi, 0), (0, -1, phi), (0, 1, phi), (0, -1, -phi), (0, 1, -phi), (phi, 0, -1), (phi, 0, 1), (-phi, 0, -1), (-phi, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
         (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    def norm(p):
        l = (p[0] ** 2 + p[1] ** 2 + p[2] ** 2) ** 0.5
        return (p[0] / l, p[1] / l, p[2] / l)
    v = [norm(p) for p in v]
    for _ in range(3):
        mid, nf = {}, []
        def m(a, b):
            k = (min(a, b), max(a, b))
            if k not in mid:
                p = norm(tuple((v[a][i] + v[b][i]) / 2 for i in range(3)))
                v.append(p); mid[k] = len(v) - 1
            return mid[k]
        for (a, b, c) in f:
            ab, bc, ca = m(a, b), m(b, c), m(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    os.makedirs(work, exist_ok=True)
    src = os.path.join(work, "canary_sphere.off")
    with open(src, "w") as o:
        o.write(f"OFF\n{len(v)} {len(f)} 0\n")
        for p in v: o.write(f"{p[0]!r} {p[1]!r} {p[2]!r}\n")
        for t in f: o.write(f"3 {t[0]} {t[1]} {t[2]}\n")
    base = os.path.join(work, "canary_out")
    p = subprocess.run([binary, "-i", src, "-o", base + ".msh", "--no-binary", "--level", "6"], capture_output=True, text=True, timeout=600, cwd=work)
    msh = next((x for x in (base + ".msh", base + ".msh.msh") if os.path.exists(x)), None)
    if p.returncode != 0 or msh is None:
        print("canary FAILED: fTetWild did not write a mesh:", (p.stderr or p.stdout)[-300:]); return 1
    dst = os.path.join(work, "canary_surface.off")
    tets, tris = msh_surface(msh, dst)
    lines = open(dst).read().split("\n")
    nv = int(lines[1].split()[0]); pts = [tuple(map(float, lines[2 + i].split())) for i in range(nv)]
    tr = [tuple(map(int, l.split()[1:4])) for l in lines[2 + nv:] if l.strip()]
    edges = Counter()
    vol = 0.0
    for (a, b, c) in tr:
        for e in ((a, b), (b, c), (c, a)):
            edges[e] += 1
        pa, pb, pc = pts[a], pts[b], pts[c]
        vol += (pa[0] * (pb[1] * pc[2] - pb[2] * pc[1]) - pa[1] * (pb[0] * pc[2] - pb[2] * pc[0]) + pa[2] * (pb[0] * pc[1] - pb[1] * pc[0])) / 6
    closed = all(edges.get((b, a), 0) == n == 1 for (a, b), n in edges.items())
    ref = 0.0   # the input's own volume (not the analytic sphere: the faces are a polyhedron)
    for (a, b, c) in f:
        pa, pb, pc = v[a], v[b], v[c]
        ref += (pa[0] * (pb[1] * pc[2] - pb[2] * pc[1]) - pa[1] * (pb[0] * pc[2] - pb[2] * pc[0]) + pa[2] * (pb[0] * pc[1] - pb[1] * pc[0])) / 6
    ok = closed and abs(vol - ref) < 0.02 * ref
    print(f"canary {'ok' if ok else 'FAILED'}: tets {tets}, surface triangles {tris}, closed and consistently oriented {closed}, volume {vol:.4f} (input {ref:.4f})")
    return 0 if ok else 1

def num(r, k):
    v = r.get(k)
    if isinstance(v, str):
        try:
            v = float(v)
        except ValueError:
            return None
    return v if isinstance(v, (int, float)) and not math.isnan(v) else None

def wn_derived(r):
    """from the winding number matrix (wn_matrix, 16 counts [input bin * 4 + result bin], bins: w < -0.5, |w| < 0.5, one layer, >= 1.5): the sign-agnostic occupied space of the
    input and of the result (a bin other than |w| < 0.5), the share of it that is lost, the share of the result's that is added, and 1 - IoU of the two. These do not depend on how
    the sampled volume reference orients an input whose signed volume is dominated by inside-out or open parts. None without a matrix or an empty input"""
    m = r.get("wn_matrix")
    if not m or len(m) != 16:
        return None
    occ = (0, 2, 3)
    a = sum(m[i * 4 + j] for i in occ for j in range(4))            # input occupied
    b = sum(m[i * 4 + j] for i in range(4) for j in occ)            # result occupied
    both = sum(m[i * 4 + j] for i in occ for j in occ)
    if a == 0 or a + b - both == 0:
        return None
    return {"wn_lost": 1 - both / a, "wn_added": (1 - both / b) if b else 0.0, "wn_1miou": 1 - both / (a + b - both)}

NEST_CLASSES = (
    ("refused", "outward nested shells, refused (\"nesting ambiguous\")"),
    ("inward_cavity", "inward shells nested in inward shells, silently read as a cavity (#2609)"),
    ("mixed_cavity", "closed parts of both signs, a negative part kept in the result (a cavity, or an inward part inside)"),
    ("outward_union", "outward nested shells flipped by the nesting reading but not refused (the result is not the cavity reading)"),
)

def nest_class(r):
    """the nesting case of a row (#2609), from the input's closed parts by sign, the result's inside-out parts and the repair's account: None where none applies"""
    if r.get("verdict") == "failed" and "nesting ambiguous" in (r.get("reason") or ""):
        return "refused"
    if r.get("verdict") not in ("clean", "not clean"):
        return None
    pos, neg, out_neg = r.get("closed_pos_parts_in"), r.get("closed_neg_parts_in"), r.get("inside_out_parts_out")
    if pos is None or neg is None or out_neg is None:
        return None
    if pos == 0 and neg >= 2 and out_neg >= 1:
        return "inward_cavity"
    if pos >= 1 and neg >= 1 and out_neg >= 1:
        return "mixed_cavity"
    if (r.get("flipped_by_nesting") or 0) > 0:
        return "outward_union"
    return None

def print_nesting(rs):
    """counts and ids of the nesting cases (the owner decision of #2609 needs the numbers)"""
    by = {k: [] for k, _ in NEST_CLASSES}
    for r in rs:
        k = nest_class(r)
        if k:
            by[k].append(r)
    print("\n### Nested shells (#2609): how many models fall into each case\n")
    print("| case | models | ids (first 25) |")
    print("|---|---|---|")
    for k, name in NEST_CLASSES:
        ids = sorted((r["id"] for r in by[k]), key=int)
        print(f"| {name} | {len(ids)} | {', '.join(ids[:25])}{' ...' if len(ids) > 25 else ''} |")

def pct(a, q):
    a = sorted(a)
    return a[min(len(a) - 1, int(q * len(a)))] if a else float("nan")

# metric -> (key, transform, report thresholds). Thresholds describe outliers only; they pass or fail nothing.
METRICS = [
    ("volume change vs the reference solid (|extra - missing|)", "vol_change", abs, (0.001, 0.01, 0.05)),
    ("volume missing (share of the reference solid the result lacks)", "vol_missing", None, (0.001, 0.01, 0.05)),
    ("volume extra (share of the result outside the reference solid)", "vol_extra", None, (0.001, 0.01, 0.05)),
    ("1 - volume IoU", "vol_iou", lambda x: 1 - x, (0.001, 0.01, 0.05)),
    ("outer: |extra - missing| against the outer faces' solid", "outer_vol_change", abs, (0.001, 0.01, 0.05)),
    ("Hausdorff result -> input, certified upper bound (tolerance 1e-6) / diagonal", "hd_res_in", None, (1e-4, 1e-3, 1e-2)),
    ("sampled input -> result, outer surface only, max / diagonal", "outer_max_in_res", None, (1e-4, 1e-3, 1e-2)),
    ("sampled input -> result, all faces, max / diagonal (interior walls count)", "max_in_res", None, (1e-3, 1e-2, 1e-1)),
    ("chamfer (mean both directions) / diagonal", "chamfer", None, (1e-4, 1e-3, 1e-2)),
    ("winding number occupied space lost (|w| >= 0.5 of the input, sign-agnostic, 20000 points)", "wn_lost", None, (0.01, 0.05, 0.2)),
    ("winding number occupied space added (result's occupied space the input lacks)", "wn_added", None, (0.01, 0.05, 0.2)),
    ("winding number 1 - IoU of the occupied spaces", "wn_1miou", None, (0.01, 0.05, 0.2)),
]

def summary(paths):
    seen, rs, ext = set(), [], []
    for r in load_rows(paths):
        if r.get("case") not in seen:
            seen.add(r.get("case")); (ext if r.get("tool") else rs).append(r)
    summary_repair(rs)
    for tool_name in sorted({r["tool"] for r in ext}):
        summary_external(rs, [r for r in ext if r["tool"] == tool_name])
    return 0

def summary_external(rs, ext):
    """the external tool's results (black box) on the same models: verdicts, the measures of the same table, and a pairwise comparison with our repair"""
    ours = {r["id"]: r for r in rs}
    print(f"\n## {ext[0]['tool']} on the same models ({len(ext)} cases)\n")
    if ext[0]['tool'] == "ftetwild":
        print("What the numbers measure: the boundary surface of fTetWild's tetrahedral mesh against the input (an envelope-based tet mesher with a default tolerance of about 1e-3 of the diagonal, a different kind of tool than a repair like MeshFix), so a Hausdorff of that order is by design and its time includes process start and file I/O.\n")
    print("verdicts: " + ", ".join(f"{k} {n}" for k, n in Counter(r["verdict"] for r in ext).most_common()) + "\n")
    ms = [r for r in ext if r["verdict"] in ("clean", "not clean") and r.get("fm_ok") is not None]
    for r in ms:
        r.update(wn_derived(r) or {})
    print("| measure | n | median | p95 | p99 | max | > t1 | > t2 | > t3 | thresholds |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for name, key, f, th in METRICS:
        a = [f(v) if f else v for r in ms for v in [num(r, key)] if v is not None]
        print(f"| {name} | {len(a)} | {pct(a, .5):.2e} | {pct(a, .95):.2e} | {pct(a, .99):.2e} | {max(a, default=float('nan')):.2e} | "
              + " | ".join(f"{sum(1 for x in a if x > t)} ({100 * sum(1 for x in a if x > t) / max(1, len(a)):.1f} %)" for t in th) + " |")
    both = [(ours[r["id"]], r) for r in ms if r["id"] in ours and ours[r["id"]]["verdict"] == "clean" and ours[r["id"]].get("fm_ok") is not None]
    for a, b in both:
        a.update(wn_derived(a) or {})
    print(f"\nPaired on {len(both)} models where both tools returned a measured result (a margin of 0.01 counts as equal; smaller 1 - IoU of the winding number occupied spaces is closer to the input):\n")
    for key, name in (("wn_1miou", "winding number 1 - IoU"), ("vol_iou", "volume IoU (higher is closer)"), ("hd_res_in", "Hausdorff result -> input (closed inputs)")):
        w = l = t = 0
        for a, b in both:
            if key == "hd_res_in" and a.get("open_edges_in") != 0:
                continue
            x, y = num(a, key), num(b, key)
            if x is None or y is None:
                continue
            x, y = (-x, -y) if key == "vol_iou" else (x, y)   # (smaller is closer in all three)
            m = 0.01 if key != "hd_res_in" else 1e-4
            if x < y - m: w += 1
            elif y < x - m: l += 1
            else: t += 1
        print(f"- {name}: ours closer {w}, {ext[0]['tool']} closer {l}, equal {t}")
    bad = [r for r in ext if r["verdict"] not in ("clean",)]
    if bad:
        print(f"\n{len(bad)} cases without a measured clean result: " + ", ".join(sorted({f"{r['id']} ({r['verdict']})" for r in bad[:40]})))

def summary_repair(rs):
    print(f"## Repair fidelity on Thingi10K self-intersecting models ({len(rs)} cases)\n")
    c = Counter(r["verdict"] for r in rs)
    print("verdicts: " + ", ".join(f"{k} {n}" for k, n in sorted(c.items(), key=lambda t: -t[1])) + "\n")
    probes = [r for r in rs if r["verdict"] == "probe"]
    rs = [r for r in rs if r["verdict"] != "probe"]
    ms = [r for r in rs if r["verdict"] in ("clean", "not clean") and r.get("fm_ok") is not None]
    for r in ms:
        r.update(wn_derived(r) or {})
    print(f"{len(ms)} cases were measured (Apply() true with a result). Paths: " +
          ", ".join(f"{k} {n}" for k, n in Counter(r.get("path", "?") for r in ms).most_common()) + "\n")
    to = {k: sum(1 for r in ms if r.get(k)) for k in ("fm_timeout", "hd_timeout")}
    print(f"measures that ran out of their budget (left out of the rates): sampled {to['fm_timeout']}, Hausdorff {to['hd_timeout']}\n")
    print("Thresholds are reporting bins, not pass criteria. Volumes are shares of the reference solid; distances are shares of the input's bounding box diagonal.\n")
    print("| measure | n | median | p95 | p99 | max | > t1 | > t2 | > t3 | thresholds |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    vals = {}
    for name, key, f, th in METRICS:
        xs = []
        for r in ms:
            v = num(r, key)
            if v is not None:
                xs.append((f(v) if f else v, r))
        vals[key] = xs
        a = [x for x, _ in xs]
        cnt = [sum(1 for x in a if x > t) for t in th]
        print(f"| {name} | {len(a)} | {pct(a, .5):.2e} | {pct(a, .95):.2e} | {pct(a, .99):.2e} | {max(a, default=float('nan')):.2e} | "
              + " | ".join(f"{n} ({100 * n / max(1, len(a)):.1f} %)" for n in cnt) + " | " + ", ".join(f"{t:g}" for t in th) + " |")
    closed = [r for r in ms if r.get("open_edges_in") == 0]
    if any("open_edges_in" in r for r in ms):
        print(f"\n{len(closed)} of {len(ms)} measured inputs are closed (no open edge). A result is closed, so on an open input its hole caps lie far from the input: "
              "the Hausdorff distance result -> input is meaningful on the closed inputs only:\n")
        print("| closed inputs | n | median | p95 | p99 | max | > t1 | > t2 | > t3 |")
        print("|---|---|---|---|---|---|---|---|---|")
        for name, key, f, th in METRICS:
            if key not in ("hd_res_in", "vol_change", "vol_iou", "wn_1miou"):
                continue
            a = [f(v) if f else v for r in closed for v in [num(r, key)] if v is not None]
            print(f"| {name} | {len(a)} | {pct(a, .5):.2e} | {pct(a, .95):.2e} | {pct(a, .99):.2e} | {max(a, default=float('nan')):.2e} | "
                  + " | ".join(f"{sum(1 for x in a if x > t)} ({100 * sum(1 for x in a if x > t) / max(1, len(a)):.1f} %)" for t in th) + " |")
    print_nesting(rs)
    bad = [r for r in rs if r["verdict"] not in ("clean",)]
    if bad:
        print("\n### Cases without a measured clean result (id, triangles, verdict, path, reason)\n")
        print("| id | tris | verdict | path | reason |")
        print("|---|---|---|---|---|")
        for r in sorted(bad, key=lambda r: int(r["id"]))[:80]:
            print(f"| {r['id']} | {r.get('tris_in', '')} | {r['verdict']} | {r.get('path', '')} | {(r.get('not_clean') or r.get('reason') or r.get('error') or '')[:90]} |")
        if len(bad) > 80:
            print(f"\n({len(bad) - 80} more)")
    for name, key, f, th in METRICS:
        xs = sorted(vals[key], key=lambda t: -t[0])[:12]
        if not xs:
            continue
        print(f"\n### Worst cases: {name}\n")
        print("| id | tris in | tris out | path | value | apply ms |")
        print("|---|---|---|---|---|---|")
        for x, r in xs:
            print(f"| {r['id']} | {r.get('tris_in', '')} | {r.get('tris_out', '')} | {r.get('path', '')} | {x:.3e} | {r.get('apply_ms', '')} |")
    return 0

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--count", type=int, default=0); p.add_argument("--max-tris", type=int, default=MAX_TRIS)
    p.add_argument("--mode", default="on", choices=("on", "off")); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p.add_argument("--ids", default="")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out")
    p.add_argument("--timeout", type=int, default=300); p.add_argument("--budget", type=int, default=60); p.add_argument("--probe", action="store_true"); p.add_argument("--meshfix", default=""); p.add_argument("--ftetwild", default="")
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "RepairFidelityThingi.dll"))
    p = sp.add_parser("ftetwild-canary"); p.add_argument("binary"); p.add_argument("work")
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards:
            sys.exit("shard must be in [0, shards)")
        plan(a.out, a.count, a.max_tris, a.mode, a.shard, a.shards, [x for x in a.ids.split(',') if x])
    elif a.cmd == "ftetwild-canary": sys.exit(ftetwild_canary(a.binary, a.work))
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.budget, a.tool, a.probe, a.meshfix or None, a.ftetwild or None)
    else: sys.exit(summary(a.paths))

if __name__ == "__main__":
    main()
