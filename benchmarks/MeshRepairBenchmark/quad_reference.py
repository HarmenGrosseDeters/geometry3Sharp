#!/usr/bin/env python3
"""Reference comparison of QuadRemesher with Instant Meshes (BSD-3) and QuadriFlow (MIT) on Thingi10K, run by quad-reference.yml, and with
QuadWild (GPL-3, the Bi-MDF fork cgg-bern/quadwild-bimdf, run as a black box on runners only) by quad-quadwild.yml.

  quad_reference.py run IDS OUTDIR [--tools ours,instant,quadriflow,quadwild] [--edge 0.04] [--timeout 600] [--deadline-min 0] [--ext .stl]
      per model and tool one row in OUTDIR/raw/<tool>.jsonl: the external tools run as black boxes on the runner (paths in
      INSTANT_MESHES and QUADRIFLOW), get the input as OBJ (BENCH_REPAIR=quadprep) and a target of area / edge^2 quads with edge =
      EDGE x bounding box diagonal (the target the library's QuadRemesher gets); their output is judged by the same code as ours
      (BENCH_REPAIR=quadeval: closed, manifold, the input's Euler characteristic = success).
  quad_reference.py canary DIR [--edge 0.1] [--timeout 300]   QuadWild on a procedural sphere and box written to DIR; exit 1 if a
      result is missing, empty or not closed (a broken build must not give a silent 0 %)
  quad_reference.py merge OUT SHARD_DIR...   concatenate the raw rows of the shards
  quad_reference.py report OUT [LIST]        markdown table by tool, size class and genus (to stdout)
No mesh is committed; the models are fetched by fetch_data.py --ids.
"""
import glob, json, math, os, resource, shutil, statistics, subprocess, sys, tempfile, time

MEM_LIMIT = 6 << 30   # bytes per tool process: a huge input must fail one row, not take the runner down (shard 0 of run 48773770566 died on a 939k triangle model)


def limit_memory():
    resource.setrlimit(resource.RLIMIT_AS, (MEM_LIMIT, MEM_LIMIT))

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(HERE, "run.sh")


def ours_env():
    """Extra BENCH_QUAD_* variables for the run of our remesher, from cases/quad_ours_env.txt next to this script (KEY=VALUE lines, # comments);
    the file is absent on master, so a default run is unchanged. The workflow cannot pass them (a workflow input would be an owner decision)."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cases", "quad_ours_env.txt")
    env = {}
    if os.path.exists(path):
        for line in open(path):
            line = line.split("#", 1)[0].strip()
            if "=" in line:
                k, v = line.split("=", 1)
                if k.strip().startswith("BENCH_QUAD_"):
                    env[k.strip()] = v.strip()
    return env


def bench(mesh, env_extra, timeout):
    env = dict(os.environ, TIMEOUT=str(timeout), DOTNET_GCHeapHardLimit=format(MEM_LIMIT, "x"), **env_extra)   # managed heap hard limit: OutOfMemoryException instead of a killed runner
    out = subprocess.run([RUN, mesh], env=env, capture_output=True, text=True).stdout
    lines = [x for x in out.splitlines() if x.strip()]
    try:
        return json.loads(lines[-1])
    except (ValueError, IndexError):
        return {"file": os.path.basename(mesh), "status": "timeout_or_crash"}


def tool_cmd(tool, src, dst, faces, edge):
    if tool == "instant":
        # -d: deterministic, -f: target face count, -o: batch mode (no GUI). The pinned build writes about 4.05 times the quads it is asked for
        # (200 -> 808, 800 -> 3314, 3200 -> 13028 on a sphere, measured), so it gets a quarter of the target; the report shows faces / target
        return [os.environ["INSTANT_MESHES"], src, "-o", dst, "-f", str(max(2, int(round(faces / 4.0)))), "-d"]
    if tool == "quadriflow":
        return [os.environ["QUADRIFLOW"], "-i", src, "-o", dst, "-f", str(faces)]
    raise ValueError("unknown tool " + tool)


def obj_faces(path):
    """Face index lists of an OBJ (1-based or negative indices, v/vt/vn tokens), or None when the file is missing."""
    if not os.path.exists(path):
        return None
    nv, faces = 0, []
    for line in open(path, errors="replace"):
        t = line.split()
        if not t:
            continue
        if t[0] == "v":
            nv += 1
        elif t[0] == "f":
            idx = [int(x.split("/")[0]) for x in t[1:]]
            faces.append([i - 1 if i > 0 else nv + i for i in idx])
    return faces


def is_closed(faces):
    """Every undirected edge in exactly two faces (closed and edge-manifold); the canary's check, the rows are judged by quadeval."""
    count = {}
    for f in faces:
        for a, b in zip(f, f[1:] + f[:1]):
            e = (min(a, b), max(a, b))
            count[e] = count.get(e, 0) + 1
    return bool(count) and all(c == 2 for c in count.values())


def quadwild_scale_config(src_cfg, dst_cfg, scale):
    lines = [x for x in open(src_cfg).read().splitlines() if not x.startswith("scaleFact")]
    with open(dst_cfg, "w") as w:
        w.write("\n".join(lines + ["scaleFact %.6g" % scale]) + "\n")


def run_quadwild(src, dst, faces, timeout):
    """QuadWild (cgg-bern/quadwild-bimdf, a GPL-3 binary run as a black box; QUADWILD_DIR is its built checkout) as its README documents it:
    `quadwild <mesh> 2 <prep_config>` (remesh, field, tracing; writes <mesh>_rem_p0.obj) and then
    `quad_from_patches <mesh>_rem_p0.obj 123 <main_config>` (quantization with the Bi-MDF flow solver, no Gurobi; writes *quadrangulation_smooth.obj).
    Density: QuadWild has no face-count input, only scaleFact (larger = larger quads), so the driver calibrates: pass 1 with scaleFact 1 gives F1
    faces; quad area scales with scaleFact^2, so pass 2 reruns quad_from_patches (same patches) with scaleFact = sqrt(F1 / target). The rows log
    both (qw_faces_pass1, qw_scale); the report's faces / target column shows the density reached. Returns (rc, extra row fields)."""
    qw = os.environ["QUADWILD_DIR"]
    binq, binp = os.path.join(qw, "build", "Build", "bin", "quadwild"), os.path.join(qw, "build", "Build", "bin", "quad_from_patches")
    t_end = time.monotonic() + timeout
    extra = {}
    with tempfile.TemporaryDirectory() as tmp:
        mesh = os.path.join(tmp, "m.obj")
        shutil.copyfile(src, mesh)
        prep = os.path.join(tmp, "prep.txt")
        with open(prep, "w") as w:   # basic_setup.txt of the pinned commit: remesh on, sharp features at 35 degrees, alpha 0.01, scaleFact 1
            w.write("do_remesh 1\nsharp_feature_thr 35\nalpha 0.01\nscaleFact 1\n")

        def step(cmd):
            left = t_end - time.monotonic()
            if left <= 1:
                return "timeout"
            try:
                r = subprocess.run(cmd, cwd=qw, capture_output=True, text=True, timeout=left, preexec_fn=limit_memory)   # cwd: the configs name files relative to the checkout
                if r.returncode != 0:
                    extra["qw_err_" + os.path.basename(cmd[0])] = (r.stderr[-300:] + " | " + r.stdout[-300:]).replace("\n", " / ")
                return r.returncode
            except subprocess.TimeoutExpired:
                return "timeout"

        rc = step([binq, mesh, "2", prep])
        p0 = os.path.join(tmp, "m_rem_p0.obj")
        if rc != 0 or not os.path.exists(p0):
            return rc if rc != 0 else "no_rem_p0", extra
        main_src = os.path.join(qw, "config", "main_config", "flow_noalign_lemon.txt")   # the README's example config

        def quads(scale):
            for f in glob.glob(os.path.join(tmp, "*quadrangulation*.obj")):
                os.remove(f)
            cfg = os.path.join(tmp, "main.txt")
            quadwild_scale_config(main_src, cfg, scale)
            r = step([binp, p0, "123", cfg])
            out = sorted(glob.glob(os.path.join(tmp, "*quadrangulation_smooth.obj")))
            return r, (out[0] if out else None)

        # scaleFact is not a quad-area power law on this fork (a sphere gave 24 faces at 1 and 248152 at 0.48), so search the scale in log space:
        # start at 1, then bracket and bisect (at most 7 runs, or the timeout) until the face count is within a factor 1.5 of the target
        tries = []   # (scale, rc, out, faces)

        def probe(sc):
            r, o = quads(sc)
            if o:   # quads() clears the previous outputs, so keep this one under a name its glob does not match
                keep = os.path.join(tmp, "keep%d.obj" % len(tries))
                shutil.copyfile(o, keep)
                o = keep
            n = len(obj_faces(o) or []) if o else 0
            tries.append((sc, r, o, n))
            return n

        def err(t):
            return abs(math.log(t[3] / float(faces))) if t[3] > 0 and faces > 0 else 1e9

        n = probe(1.0)
        extra["qw_faces_pass1"] = n
        lo, hi = None, None   # lo: a scale that gave too many faces or failed (too fine); hi: one that gave too few (too coarse); lo < hi
        sc = 1.0
        for _ in range(6):
            if faces <= 0 or (n > 0 and faces / 1.5 <= n <= faces * 1.5):
                break
            if n == 0 or n > faces:
                lo = sc
            else:
                hi = sc
            sc = math.sqrt(lo * hi) if lo and hi else (lo * 2.0 if lo else hi * 0.5)
            if t_end - time.monotonic() <= 1:
                break
            n = probe(sc)
        good = [t for t in tries if t[2]]
        out, rc = (None, tries[-1][1])
        if good:
            best = min(good, key=err)
            rc, out = best[1], best[2]
            extra["qw_scale"] = round(best[0], 4)
            extra["qw_tries"] = len(tries)
        if not out:
            return rc if rc != 0 else "no_output", extra
        shutil.copyfile(out, dst)
        return rc, extra


def sphere_obj(path, n=3):
    """Icosphere (subdivided n times), a closed genus 0 triangle mesh."""
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
         (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [tuple(c / math.sqrt(sum(x * x for x in p)) for c in p) for p in v]
    for _ in range(n):
        mid, nf = {}, []

        def m(a, b):
            k = (min(a, b), max(a, b))
            if k not in mid:
                p = [(x + y) / 2 for x, y in zip(v[a], v[b])]
                r = math.sqrt(sum(x * x for x in p))
                v.append(tuple(x / r for x in p))
                mid[k] = len(v) - 1
            return mid[k]
        for a, b, c in f:
            ab, bc, ca = m(a, b), m(b, c), m(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    write_obj(path, v, f)


def box_obj(path, n=8, size=(2.0, 1.0, 0.5)):
    """Axis-aligned box with an n x n grid per side, triangulated and welded: closed, genus 0, sharp 90 degree edges."""
    idx, v, f = {}, [], []

    def vid(p):
        k = tuple(round(x, 9) for x in p)
        if k not in idx:
            idx[k] = len(v)
            v.append(k)
        return idx[k]
    for axis in range(3):
        for side in (0, 1):
            u, w = [a for a in range(3) if a != axis]
            g = [[None] * (n + 1) for _ in range(n + 1)]
            for i in range(n + 1):
                for j in range(n + 1):
                    p = [0.0] * 3
                    p[axis] = side * size[axis]
                    p[u], p[w] = i / n * size[u], j / n * size[w]
                    g[i][j] = vid(p)
            for i in range(n):
                for j in range(n):
                    a, b, c, d = g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]
                    flip = (side == 1) == (axis == 1)   # outward orientation for every face of the box
                    f += [(a, c, b), (a, d, c)] if flip else [(a, b, c), (a, c, d)]
    write_obj(path, v, f)


def write_obj(path, v, f):
    with open(path, "w") as w:
        w.writelines("v %.9g %.9g %.9g\n" % p for p in v)
        w.writelines("f %d %d %d\n" % (a + 1, b + 1, c + 1) for a, b, c in f)


def tri_area_diag(path):
    vs, fs = [], []
    for line in open(path):
        t = line.split()
        if t and t[0] == "v":
            vs.append(tuple(map(float, t[1:4])))
        elif t and t[0] == "f":
            fs.append([int(x) - 1 for x in t[1:]])
    area = 0.0
    for a, b, c in fs:
        e1 = [vs[b][k] - vs[a][k] for k in range(3)]
        e2 = [vs[c][k] - vs[a][k] for k in range(3)]
        cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        area += 0.5 * math.sqrt(sum(x * x for x in cr))
    diag = math.sqrt(sum((max(p[k] for p in vs) - min(p[k] for p in vs)) ** 2 for k in range(3)))
    return area, diag


def cmd_canary(args):
    d = args[0]
    opt = dict(zip(args[1::2], args[2::2]))
    edge, timeout = float(opt.get("--edge", "0.1")), int(opt.get("--timeout", "300"))
    os.makedirs(d, exist_ok=True)
    bad = []
    for name, make in (("sphere", sphere_obj), ("box", box_obj)):
        src, dst = os.path.join(d, name + ".obj"), os.path.join(d, name + "_quad.obj")
        make(src)
        area, diag = tri_area_diag(src)
        target = max(8, int(round(area / (edge * diag) ** 2)))
        t0 = time.monotonic()
        rc, extra = run_quadwild(src, dst, target, timeout)
        faces = obj_faces(dst)
        closed = bool(faces) and is_closed(faces)
        nq = sum(1 for x in faces or [] if len(x) == 4)
        print("canary %s: rc %s, target %d, faces %s, quads %d, closed %s, %.1f s, %s" % (
            name, rc, target, len(faces) if faces is not None else "none", nq, closed, time.monotonic() - t0, extra), flush=True)
        if not faces or not closed:
            bad.append(name)
    if bad:
        print("::error::QuadWild canary failed on " + ", ".join(bad) + " (no output or not closed)")
        sys.exit(1)


def run_tmesh_eval(dll, mode, mesh, edge, timeout):
    env = dict(os.environ, DOTNET_GCHeapHardLimit=format(MEM_LIMIT, "x"))
    check_scale = os.environ.get("TMESH_CHECK_SCALE", "1")
    tool = "tmesh" if mode == "tmesh" else "ours"
    mid = os.path.splitext(os.path.basename(mesh))[0]
    t0 = time.monotonic()
    try:
        cp = subprocess.run(
            ["dotnet", dll, mode, mesh, str(edge), check_scale],
            env=env, capture_output=True, text=True, timeout=timeout
        )
        lines = [x for x in cp.stdout.splitlines() if x.strip().startswith("{")]
        if cp.returncode == 0 and lines:
            try:
                row = json.loads(lines[-1])
                if isinstance(row, dict):
                    row.setdefault("id", mid)
                    return row
                return {"id": mid, "file": os.path.basename(mesh), "tool": tool, "q_status": "BadOutput", "oracle_ok": False, "q_error": ("JSON root is " + type(row).__name__)[:180], "t_total_ms": int((time.monotonic() - t0) * 1000)}
            except (ValueError, TypeError) as exc:
                return {"id": mid, "file": os.path.basename(mesh), "tool": tool, "q_status": "BadOutput", "oracle_ok": False, "q_error": ("JSONDecodeError: " + str(exc))[:180], "t_total_ms": int((time.monotonic() - t0) * 1000)}
        err = (cp.stderr or cp.stdout or f"returncode={cp.returncode}")[:180]
        if cp.returncode != 0:
            err = f"rc={cp.returncode}: " + err[:170]
        return {"id": mid, "file": os.path.basename(mesh), "tool": tool, "q_status": "NoOutput" if cp.returncode == 0 else "EvalError", "oracle_ok": False, "q_error": err, "t_total_ms": int((time.monotonic() - t0) * 1000)}
    except subprocess.TimeoutExpired:
        return {"id": mid, "file": os.path.basename(mesh), "tool": tool, "q_status": "Timeout", "oracle_ok": False, "t_total_ms": timeout * 1000}


def run_strict_external(dll, mesh, edge, dst, timeout):
    """strict_* fields for the output file of an external tool: folds, degenerate faces, topology, certified Hausdorff in edge lengths."""
    try:
        cp = subprocess.run(["dotnet", dll, "external", mesh, str(edge), dst], capture_output=True, text=True, timeout=timeout,
                            env=dict(os.environ, DOTNET_GCHeapHardLimit=format(MEM_LIMIT, "x")))
        lines = [x for x in cp.stdout.splitlines() if x.startswith("{")]
        row = json.loads(lines[-1]) if cp.returncode == 0 and lines else {"q_status": "EvalError", "q_error": (cp.stderr or "")[:180]}
    except subprocess.TimeoutExpired:
        row = {"q_status": "Timeout"}
    return {"strict_" + k: v for k, v in row.items() if k not in ("id", "tool")}


def cmd_run(args):
    ids_file, out = args[0], args[1]
    opt = dict(zip(args[2::2], args[3::2]))
    tools = opt.get("--tools", "ours,instant,quadriflow").split(",")
    edge, timeout = float(opt.get("--edge", "0.04")), int(opt.get("--timeout", "600"))
    deadline = float(opt.get("--deadline-min", "0")) * 60
    ext_in = opt.get("--ext", ".stl")   # the input format of data/ids/meshes (.off for the welded ABC models of quad-abc.yml)
    os.makedirs(os.path.join(out, "raw"), exist_ok=True)
    start = time.monotonic()
    meshes = os.path.join(HERE, "data", "ids", "meshes")
    for mid in [x.strip() for x in open(ids_file) if x.strip()]:
        if deadline and time.monotonic() - start > deadline:
            print("deadline reached before", mid, flush=True)
            break
        mesh = os.path.join(meshes, mid + ext_in)
        if not os.path.exists(mesh):
            continue
        rows = {}
        tmesh_dll = os.environ.get("TMESH_EVAL_DLL", "")
        if "ours" in tools:
            if tmesh_dll and os.environ.get("TMESH_EVAL_STRICT") == "1":
                rows["ours"] = run_tmesh_eval(tmesh_dll, "baseline", mesh, edge, timeout)
            else:
                rows["ours"] = bench(mesh, dict(ours_env(), BENCH_REPAIR="quad", BENCH_QUAD_EDGE=str(edge)), timeout)
        if "tmesh" in tools:
            if not tmesh_dll:
                raise RuntimeError("TMESH_EVAL_DLL must be set when running tool 'tmesh'")
            rows["tmesh"] = run_tmesh_eval(tmesh_dll, "tmesh", mesh, edge, timeout)
        ext = [t for t in tools if t not in ("ours", "tmesh")]
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = os.path.join(tmp, "in.obj"), os.path.join(tmp, "out.obj")
            prep = bench(mesh, {"BENCH_REPAIR": "quadprep", "BENCH_QUAD_OBJ": src}, timeout) if ext else {}
            for tool in ext:
                if os.path.exists(dst):
                    os.remove(dst)
                row = dict(prep, file=mid + ext_in, tool=tool)
                if not prep.get("in_area"):
                    rows[tool] = dict(row, q_status="NoInput")
                    continue
                h = edge * prep["in_diag"]
                faces = max(8, int(round(prep["in_area"] / (h * h))))
                row["target_faces"] = faces
                t0 = time.monotonic()
                if tool == "quadwild":   # two binaries and a density calibration, all within the one timeout
                    row["tool_rc"], extra = run_quadwild(src, dst, faces, timeout)
                    row.update(extra)
                else:
                    try:
                        p = subprocess.run(tool_cmd(tool, src, dst, faces, h), capture_output=True, text=True, timeout=timeout, preexec_fn=limit_memory)
                        row["tool_rc"] = p.returncode
                    except subprocess.TimeoutExpired:
                        row["tool_rc"] = "timeout"
                row["t_total_ms"] = int((time.monotonic() - t0) * 1000)
                ev = bench(mesh, {"BENCH_REPAIR": "quadeval", "BENCH_QUAD_OBJ": dst}, timeout)
                row.update({k: v for k, v in ev.items() if k not in ("file", "mode", "status", "load_ms")})
                if tmesh_dll and os.path.exists(dst):   # the strict judge of tools/QuadTMeshEval on the same output, as strict_* fields
                    row.update(run_strict_external(tmesh_dll, mesh, edge, dst, timeout))
                rows[tool] = row
        for tool, row in rows.items():
            row.setdefault("tool", tool)
            row["file"] = mid + ext_in
            with open(os.path.join(out, "raw", tool + ".jsonl"), "a") as w:
                w.write(json.dumps(row) + "\n")
        print(mid, {t: r.get("q_status") for t, r in rows.items()}, flush=True)


def cmd_merge(args):
    out = args[0]
    os.makedirs(os.path.join(out, "raw"), exist_ok=True)
    for d in args[1:]:
        raw = os.path.join(d, "raw")
        for f in sorted(x for x in os.listdir(raw) if x.endswith('.jsonl')) if os.path.isdir(raw) else []:
            with open(os.path.join(raw, f)) as r, open(os.path.join(out, "raw", f), "a") as w:
                w.write(r.read())


def load(out):
    rows = {}
    raw = os.path.join(out, "raw")
    for f in sorted(x for x in os.listdir(raw) if x.endswith('.jsonl')):
        with open(os.path.join(raw, f)) as fh:
            for line in fh:
                r = json.loads(line)
                rows.setdefault(f[:-6], []).append(r)
    return rows


def size_class(t):
    return "<2k" if t < 2000 else "2-10k" if t < 10000 else "10-40k" if t < 40000 else "40-100k" if t < 100000 else ">100k"


def genus_class(e):
    g = (2 - e) / 2 if e is not None else None
    return "?" if g is None else "0" if g <= 0 else "1" if g == 1 else "2-3" if g <= 3 else "4+"


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and x == x


def med(v, min_val=None):
    v = [x for x in v if _is_num(x) and (min_val is None or x >= min_val)]
    return "-" if not v else "%.3g" % statistics.median(v)


def table(rows, key):
    groups = {}
    for r in rows:
        groups.setdefault(key(r), []).append(r)
    out = ["| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |", "|---|---|---|---|---|---|---|---|---|"]
    for g in sorted(groups):
        rs = groups[g]
        ok = [r for r in rs if r.get("q_status") == "Success"]
        qs = [r["quads"] / r["faces"] for r in ok if _is_num(r.get("quads")) and _is_num(r.get("faces")) and r["faces"] > 0]
        ft = [r["faces"] / r["target_faces"] for r in ok if _is_num(r.get("faces")) and _is_num(r.get("target_faces")) and r["target_faces"] > 0]
        ir = [r["irregular"] / r["verts"] for r in ok if _is_num(r.get("irregular")) and _is_num(r.get("verts")) and r["verts"] > 0]
        out.append("| %s | %d | %d (%.1f %%) | %s | %s | %s | %s | %s | %s |" % (
            g, len(rs), len(ok), 100.0 * len(ok) / len(rs), med(ft), med(qs), med(ir),
            med([r.get("corner_p95") for r in ok], min_val=0),
            med([r.get("aspect_p95") for r in ok], min_val=0),
            med([r.get("t_total_ms", 0) / 1000.0 for r in rs])))
    return "\n".join(out)


def cmd_report(args):
    data = load(args[0])
    list_path = args[1] if len(args) > 1 else os.path.join(HERE, "cases", "quad_thingi_list850.txt")
    if os.path.exists(list_path):
        with open(list_path) as fh:
            ordered_ids = [l.strip() for l in fh if l.strip()]
    else:
        ordered_ids = []
    tuning_ids = set(ordered_ids[:50])
    preview_rest_ids = set(ordered_ids[50:120])
    heldout_ids = set(ordered_ids[120:])
    heldout_label = "held-out(120:%d)" % len(ordered_ids) if len(ordered_ids) > 120 else "held-out(120:)"
    print("# QuadRemesher against " + ", ".join(t for t in data if t != "ours") + "\n")
    print("Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).\n")
    for tool, rows in data.items():
        for r in rows:
            r["_size"] = size_class(r.get("in_tris", r.get("before_tris", 0)) or 0)
            r["_genus"] = genus_class(r.get("in_euler"))
            mid = r.get("id") or os.path.splitext(r.get("file", ""))[0]
            r["_split"] = (
                "tuning(0:50)" if mid in tuning_ids
                else "preview(50:120)" if mid in preview_rest_ids
                else heldout_label if mid in heldout_ids
                else "other"
            )
        print("## %s\n\n%s\n\n%s\n\n%s\n" % (tool, table(rows, lambda r: "all"), table(rows, lambda r: r["_size"]), table(rows, lambda r: "genus " + r["_genus"])))
        if any("oracle_ok" in r for r in rows):
            print("### %s — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split\n" % tool)
            for label, sub in [
                ("all", rows),
                ("tuning(0:50)", [r for r in rows if r["_split"] == "tuning(0:50)"]),
                ("preview(50:120)", [r for r in rows if r["_split"] == "preview(50:120)"]),
                (heldout_label, [r for r in rows if r["_split"] == heldout_label]),
                ("other", [r for r in rows if r["_split"] == "other"]),
            ]:
                if not sub:
                    continue
                n = len(sub)
                ok = [r for r in sub if r.get("oracle_ok")]
                qok = [
                    r for r in ok
                    if _is_num(r.get("faces")) and _is_num(r.get("target_faces")) and r["target_faces"] > 0
                    and (r["faces"] / r["target_faces"]) <= 1.5
                    and _is_num(r.get("hausdorff_max_s"))
                    and 0 <= r["hausdorff_max_s"] <= 0.5
                ]
                succ = [r for r in sub if r.get("q_status") == "Success"]
                uv_all = [r for r in sub if (r.get("uv_folded_pre_round") or 0) > 0]
                uv_fail = [r for r in sub if not r.get("oracle_ok") and (r.get("uv_folded_pre_round") or 0) > 0]
                sc = [r for r in ok if "scale_2k_exact" in r]
                sc_ok = sum(1 for r in sc if r["scale_2k_exact"])
                hd = [r.get("hausdorff_max_s") for r in ok]
                ft = [r["faces"] / r["target_faces"] for r in ok if _is_num(r.get("faces")) and _is_num(r.get("target_faces")) and r["target_faces"] > 0]
                ir = [r["irregular"] / r["verts"] for r in ok if _is_num(r.get("irregular")) and _is_num(r.get("verts")) and r["verts"] > 0]
                ex_uv = [r.get("id") or os.path.splitext(r.get("file", ""))[0] for r in uv_fail[:10]]
                print("- **%s** (N=%d): Status==Success `%d/%d (%.1f %%)`, validity `oracle_ok` `%d/%d (%.1f %%)`, quality (`f/t<=1.5 & H<=0.5s`) `%d/%d (%.1f %%)`, `2^k` bit-identical `%d/%d`, Hausdorff max/s median `%s`, faces/target median `%s`, irregular/v median `%s`, UV fold-over pre-round `%d/%d` (failures: `%d/%d`, ex `%s`)" % (
                    label, n, len(succ), n, 100.0 * len(succ) / n, len(ok), n, 100.0 * len(ok) / n, len(qok), n, 100.0 * len(qok) / n, sc_ok, len(sc),
                    med(hd, min_val=0), med(ft), med(ir), len(uv_all), n, len(uv_fail), max(0, n - len(ok)), ex_uv))
            reasons = {}
            for r in rows:
                if r.get("oracle_ok"):
                    continue
                st = r.get("q_status", "Unknown")
                if st in ("Timeout", "NoOutput", "BadOutput", "EvalError", "Exception"):
                    k = st
                elif r.get("tmesh_reason"):
                    k = r["tmesh_reason"].split(":")[0]
                else:
                    k = st
                if k == "Success":
                    k = "Success_Failed_Strict_Oracle"
                reasons.setdefault(k, []).append(r.get("id") or os.path.splitext(r.get("file", ""))[0])
            if reasons:
                print("\nFailure classes (%s):" % tool)
                for k, ids_list in sorted(reasons.items(), key=lambda kv: -len(kv[1])):
                    print("- `%s`: %d (examples: %s)" % (k, len(ids_list), ids_list[:6]))
            print()


if __name__ == "__main__":
    cmds = {"run": cmd_run, "canary": cmd_canary, "merge": cmd_merge, "report": cmd_report}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds:
        sys.exit(__doc__)
    cmds[sys.argv[1]](sys.argv[2:])
