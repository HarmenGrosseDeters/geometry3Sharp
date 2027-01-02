#!/usr/bin/env python3
"""Reference comparison of QuadRemesher with Instant Meshes (BSD-3) and QuadriFlow (MIT) on Thingi10K, run by quad-reference.yml, and with
QuadWild (GPL-3, the Bi-MDF fork cgg-bern/quadwild-bimdf, run as a black box on runners only) by quad-quadwild.yml.

  quad_reference.py run IDS OUTDIR [--tools ours,retries,instant,quadriflow,quadriflow-sat,quadwild] [--edge 0.04] [--timeout 600] [--deadline-min 0] [--ext .stl]
      per model and tool one row in OUTDIR/raw/<tool>.jsonl: the external tools run as black boxes on the runner (paths in
      INSTANT_MESHES and QUADRIFLOW), get the input as OBJ (BENCH_REPAIR=quadprep) and a target of area / edge^2 quads with edge =
      EDGE x bounding box diagonal (the target the library's QuadRemesher gets); their output is judged by the same code as ours
      (BENCH_REPAIR=quadeval: closed, manifold, the input's Euler characteristic = success).
      With QUAD_JUDGE_DLL (tools/QuadJudge) every closed result is also judged for folds, two-sided distance and face count (clean, at_density);
      `ours` is then the default QuadRemesher and `retries` the one with all its opt-in retries (only run where the default is refused: a
      result that closes without them is the same bit for bit).
  quad_reference.py canary DIR [--edge 0.1] [--timeout 300]   QuadWild on a procedural sphere and box written to DIR; exit 1 if a
      result is missing, empty or not closed (a broken build must not give a silent 0 %)
  quad_reference.py merge OUT SHARD_DIR...   concatenate the raw rows of the shards
  quad_reference.py report OUT               markdown table by tool, size class and genus (to stdout)
No mesh is committed; the models are fetched by fetch_data.py --ids.
"""
import glob, json, math, os, resource, shutil, statistics, subprocess, sys, tempfile, time

MEM_LIMIT = 6 << 30   # bytes per tool process: a huge input must fail one row, not take the runner down (shard 0 of run 48773770566 died on a 939k triangle model)


JUDGE_TIMEOUT = 600   # seconds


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
    if tool in ("quadriflow", "quadriflow-sat"):   # -sat: its README's flip removal, "guarantee a watertight result mesh"; needs minisat on the PATH
        return [os.environ["QUADRIFLOW"]] + (["-sat"] if tool == "quadriflow-sat" else []) + ["-i", src, "-o", dst, "-f", str(faces)]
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
    faces, then a search in log space reruns quad_from_patches (same patches) until the face count is within a factor 1.5 of the target. The rows log
    qw_faces_pass1, qw_scale and qw_tries; the report's faces / target column shows the density reached. Returns (rc, extra row fields)."""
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

        best_raw = {}   # smoothed output kept -> unsmoothed output kept

        def probe(sc):
            r, o = quads(sc)
            if o:   # quads() clears the previous outputs, so keep this one under a name its glob does not match
                keep = os.path.join(tmp, "keep%d.obj" % len(tries))
                shutil.copyfile(o, keep)
                raw = o[:-len("_smooth.obj")] + ".obj"
                if os.path.exists(raw):
                    shutil.copyfile(raw, keep[:-4] + "_raw.obj")
                    best_raw[keep] = keep[:-4] + "_raw.obj"
                o = keep
            n = len(obj_faces(o) or []) if o else 0
            tries.append((sc, r, o, n))
            return n

        def err(t):
            return abs(math.log(t[3] / float(faces))) if t[3] > 0 and faces > 0 else 1e9

        def within(n):
            return faces / 1.5 <= n <= faces * 1.5

        n = probe(1.0)
        extra["qw_faces_pass1"] = n
        extra["qw_t_first_ms"] = int((timeout - (t_end - time.monotonic())) * 1000)   # both binaries at scale 1, without the size search
        if faces > 0 and not within(n):
            # step away from 1 by factors of 1.5 towards the target, going on past scales that fail; once the target is passed, bisect.
            # If scale 1 itself fails, both directions are tried
            signs = [1 if n > faces else -1] if n > 0 else [1, -1]
            done = False
            for sign in signs:
                last_sc, last_n = 1.0, n
                for k in (1, 2, 4, 6):
                    if done or t_end - time.monotonic() <= 1 or len(tries) >= 8:
                        break
                    sc = 1.5 ** (sign * k)
                    m = probe(sc)
                    if m > 0 and within(m):
                        done = True
                    elif m > 0 and last_n > 0 and (m - faces) * (last_n - faces) < 0:
                        lo, hi = last_sc, sc
                        for _ in range(3):
                            if t_end - time.monotonic() <= 1:
                                break
                            mid = math.sqrt(lo * hi)
                            q = probe(mid)
                            if q <= 0 or within(q):
                                break
                            if (q - faces) * (last_n - faces) > 0:
                                lo = mid
                            else:
                                hi = mid
                        done = True
                    if m > 0:
                        last_sc, last_n = sc, m
        extra["qw_probes"] = " ".join("%.3g:%s:%d" % (t[0], t[1], t[3]) for t in tries)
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
        raw = best_raw.get(out)
        if raw:   # the result before QuadWild's own smoothing step, judged too
            shutil.copyfile(raw, dst + ".raw.obj")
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


def run_judge(mode, mesh, edge, timeout, output=None):
    """The JSON row of tools/QuadJudge (mode default, retries or external). timeout is for the remeshing alone, as for the external tools; the judge stops itself after JUDGE_TIMEOUT, counted from its own start, so every tool gets the same.
    The tool prints the row once before it judges, so a result whose judging fails still counts as closed (judge_status tells)."""
    t0 = time.monotonic()
    cmd = ["dotnet", os.environ["QUAD_JUDGE_DLL"], mode, mesh, str(edge)] + ([output] if output else [])
    try:
        cp = subprocess.run(cmd, env=dict(os.environ, DOTNET_GCHeapHardLimit=format(MEM_LIMIT, "x"), QUAD_JUDGE_TIMEOUT_S=str(JUDGE_TIMEOUT)),
                            capture_output=True, text=True, timeout=(0 if output else timeout) + JUDGE_TIMEOUT + 60)
        stdout, err, status = cp.stdout, "rc=%s: %s" % (cp.returncode, (cp.stderr or cp.stdout)[-160:]), "JudgeError"
    except subprocess.TimeoutExpired as exc:
        stdout, err, status = exc.stdout or "", "", "Timeout"
        stdout = stdout.decode(errors="replace") if isinstance(stdout, bytes) else stdout
    try:
        lines = [x for x in stdout.splitlines() if x.startswith("{") and x.endswith("}")]
        if lines:
            row = json.loads(lines[-1])
            if row.get("t_total_ms", 0) > timeout * 1000:
                row.update(q_status="Timeout", clean=False)
            return row
    except ValueError as exc:
        err, status = str(exc)[:160], "JudgeError"
    return {"q_status": status, "q_error": err, "clean": False, "t_total_ms": int((time.monotonic() - t0) * 1000)}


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
    late = False
    for mid in [x.strip() for x in open(ids_file) if x.strip()]:
        late = late or bool(deadline and time.monotonic() - start > deadline)
        if late:   # a row all the same, so that the report shows how many are missing
            print("deadline reached before", mid, flush=True)
            for tool in tools:
                with open(os.path.join(out, "raw", tool + ".jsonl"), "a") as w:
                    w.write(json.dumps({"tool": tool, "file": mid + ext_in, "q_status": "NotRun", "clean": False}) + "\n")
            continue
        mesh = os.path.join(meshes, mid + ext_in)
        if not os.path.exists(mesh):
            continue
        rows = {}
        judge = bool(os.environ.get("QUAD_JUDGE_DLL"))
        if judge and ours_env():
            raise RuntimeError("cases/quad_ours_env.txt is not read with QUAD_JUDGE_DLL: the judge runs the default options or all retries")
        if "ours" in tools:
            rows["ours"] = run_judge("default", mesh, edge, timeout) if judge else bench(mesh, dict(ours_env(), BENCH_REPAIR="quad", BENCH_QUAD_EDGE=str(edge)), timeout)
        for own in ("plain", "crease"):   # the remesher with its defaults, and with PreserveCreases, judged like the external tools
            if own in tools:
                rows[own] = run_judge(own, mesh, edge, timeout)
        if "retries" in tools:
            if not judge:
                raise RuntimeError("the tool 'retries' needs QUAD_JUDGE_DLL")
            if rows.get("ours", {}).get("q_status") == "Success":
                rows["retries"] = dict(rows["ours"], same_as_default=True)
            else:
                rows["retries"] = run_judge("retries", mesh, edge, timeout)
        ext = [t for t in tools if t not in ("ours", "retries", "plain", "crease")]
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = os.path.join(tmp, "in.obj"), os.path.join(tmp, "out.obj")
            prep = bench(mesh, {"BENCH_REPAIR": "quadprep", "BENCH_QUAD_OBJ": src}, timeout) if ext else {}
            if os.environ.get("QUAD_JUDGE_KEEP") and os.path.exists(src):
                shutil.copyfile(src, os.path.join(os.environ["QUAD_JUDGE_KEEP"], mid + "_in.obj"))
            for tool in ext:
                for old in (dst, dst + ".raw.obj"):
                    if os.path.exists(old):
                        os.remove(old)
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
                for a, b in ((dst, ""), (dst + ".raw.obj", "_raw")):
                    keep = os.environ.get("QUAD_JUDGE_KEEP")   # pictures runs only; never inside OUTDIR, which is uploaded
                    if keep and os.path.exists(a):
                        shutil.copyfile(a, os.path.join(keep, mid + "_" + tool + b + ".obj"))
                ev = bench(mesh, {"BENCH_REPAIR": "quadeval", "BENCH_QUAD_OBJ": dst}, timeout)
                row.update({k: v for k, v in ev.items() if k not in ("file", "mode", "status", "load_ms")})
                if judge and row.get("q_status") == "Success":
                    jr = run_judge("external", mesh, edge, timeout, dst)
                    row.update({k: v for k, v in jr.items() if k not in ("id", "tool", "q_status", "t_total_ms", "target_faces")}, judge_status=jr.get("judge_status", jr.get("q_status")))
                raw = dst + ".raw.obj"
                if judge and tool == "quadwild" and os.path.exists(raw):
                    jr = run_judge("external", mesh, edge, timeout, raw)
                    row.update({"raw_" + k: jr.get(k) for k in ("clean", "at_density", "faces", "folded", "self_int", "h", "vol", "sharp_follow", "manifold", "topo_ok", "tri_closed")})
                rows[tool] = row
        for tool, row in rows.items():
            row["tool"] = tool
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
    return "?" if not t else "<2k" if t < 2000 else "2-10k" if t < 10000 else "10-40k" if t < 40000 else "40-100k" if t < 100000 else ">100k"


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


def not_clean_reasons(r):
    """Why a closed result is not clean (every reason that applies)."""
    if r.get("judge_status") not in (None, "Success") or "topo_ok" not in r:
        return ["not judged"]
    out = [name for key, name in (("fold_crossed", "crossed face"), ("fold_against", "against the input"), ("fold_layers", "layered")) if r.get(key)]
    out += ["degenerate face"] if r.get("degenerate") else []
    out += ["inside out"] if not r.get("orient_ok", True) else []
    out += ["topology"] if not (r["topo_ok"] and r.get("tri_closed") and r.get("manifold")) else []
    out += ["distance"] if not (_is_num(r.get("h")) and r["h"] <= 1) else []
    return out


def clean_table(data):
    out = ["| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for tool, rows in data.items():
        ok = [r for r in rows if r.get("q_status") == "Success"]
        clean = [r for r in ok if r.get("clean")]
        fold, far = [r for r in ok if r.get("folded")], [r for r in ok if _is_num(r.get("h")) and r["h"] > 1]
        either = {id(r) for r in fold + far}
        pct = lambda x: "%d (%.1f %%)" % (len(x), 100.0 * len(x) / len(rows))
        out.append("| %s | %d | %s | %s | %s | %s | %s | %d | %d | %d | %s |" % (tool, len(rows), pct(ok), pct([r for r in ok if r.get("at_density")]), pct(clean),
                   pct([r for r in clean if r.get("at_density")]), pct([r for r in clean if r.get("at_density") and r.get("self_int") == 0]), len(fold), len(far), len(either), med([r.get("h") for r in clean])))
    return "\n".join(out)


def cmd_report(args):
    data = load(args[0])
    print("# QuadRemesher against " + ", ".join(t for t in data if t != "ours") + "\n")
    print("Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).\n")
    if any("clean" in r for rows in data.values() for r in rows):
        print("Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). "
              "At density = within a factor 2 of area / edge^2 faces.\n\n" + clean_table(data) + "\n")
        for tool, rows in data.items():
            count = {}
            for r in rows:
                if r.get("q_status") == "Success" and not r.get("clean"):
                    for k in not_clean_reasons(r):
                        count[k] = count.get(k, 0) + 1
            inj, found = sum(r.get("inj") or 0 for r in rows), sum(r.get("inj_found") or 0 for r in rows)
            print("- %s, closed but not clean: %s; folds put into its clean results on purpose: %d of %d found" % (
                tool, ", ".join("%s %d" % kv for kv in sorted(count.items(), key=lambda kv: -kv[1])) or "none", found, inj))
        print()
    for tool, rows in data.items():
        for r in rows:
            r["_size"] = size_class(r.get("in_tris", r.get("before_tris", 0)) or 0)
            r["_genus"] = genus_class(r.get("in_euler"))
        print("## %s\n\n%s\n\n%s\n\n%s\n" % (tool, table(rows, lambda r: "all"), table(rows, lambda r: r["_size"]), table(rows, lambda r: "genus " + r["_genus"])))


if __name__ == "__main__":
    cmds = {"run": cmd_run, "canary": cmd_canary, "merge": cmd_merge, "report": cmd_report}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds:
        sys.exit(__doc__)
    cmds[sys.argv[1]](sys.argv[2:])
