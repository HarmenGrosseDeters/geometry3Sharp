#!/usr/bin/env python3
"""Reference comparison of QuadRemesher with Instant Meshes (BSD-3) and QuadriFlow (MIT) on Thingi10K, run by quad-reference.yml.

  quad_reference.py run IDS OUTDIR [--tools ours,instant,quadriflow] [--edge 0.04] [--timeout 600] [--deadline-min 0] [--ext .stl]
      per model and tool one row in OUTDIR/raw/<tool>.jsonl: the external tools run as black boxes on the runner (paths in
      INSTANT_MESHES and QUADRIFLOW), get the input as OBJ (BENCH_REPAIR=quadprep) and a target of area / edge^2 quads with edge =
      EDGE x bounding box diagonal (the target the library's QuadRemesher gets); their output is judged by the same code as ours
      (BENCH_REPAIR=quadeval: closed, manifold, the input's Euler characteristic = success).
  quad_reference.py merge OUT SHARD_DIR...   concatenate the raw rows of the shards
  quad_reference.py report OUT [LIST]        markdown table by tool, size class and genus (to stdout)
No mesh is committed; the models are fetched by fetch_data.py --ids.
"""
import json, os, resource, statistics, subprocess, sys, tempfile, time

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
        if "ours" in tools:
            rows["ours"] = bench(mesh, dict(ours_env(), BENCH_REPAIR="quad", BENCH_QUAD_EDGE=str(edge)), timeout)
        ext = [t for t in tools if t != "ours"]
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
                try:
                    p = subprocess.run(tool_cmd(tool, src, dst, faces, h), capture_output=True, text=True, timeout=timeout, preexec_fn=limit_memory)
                    row["tool_rc"] = p.returncode
                except subprocess.TimeoutExpired:
                    row["tool_rc"] = "timeout"
                row["t_total_ms"] = int((time.monotonic() - t0) * 1000)
                ev = bench(mesh, {"BENCH_REPAIR": "quadeval", "BENCH_QUAD_OBJ": dst}, timeout)
                row.update({k: v for k, v in ev.items() if k not in ("file", "mode", "status", "load_ms")})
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
        for line in open(os.path.join(raw, f)):
            r = json.loads(line)
            rows.setdefault(f[:-6], []).append(r)
    return rows


def size_class(t):
    return "<2k" if t < 2000 else "2-10k" if t < 10000 else "10-40k" if t < 40000 else "40-100k" if t < 100000 else ">100k"


def genus_class(e):
    g = (2 - e) / 2 if e is not None else None
    return "?" if g is None else "0" if g <= 0 else "1" if g == 1 else "2-3" if g <= 3 else "4+"


def med(v):
    v = [x for x in v if isinstance(x, (int, float)) and x == x]
    return "-" if not v else "%.3g" % statistics.median(v)


def table(rows, key):
    groups = {}
    for r in rows:
        groups.setdefault(key(r), []).append(r)
    out = ["| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |", "|---|---|---|---|---|---|---|---|---|"]
    for g in sorted(groups):
        rs = groups[g]
        ok = [r for r in rs if r.get("q_status") == "Success"]
        qs = [r["quads"] / r["faces"] for r in ok if r.get("faces")]
        ft = [r["faces"] / r["target_faces"] for r in ok if r.get("faces") and r.get("target_faces")]
        ir = [r["irregular"] / r["verts"] for r in ok if r.get("verts")]
        out.append("| %s | %d | %d (%.1f %%) | %s | %s | %s | %s | %s | %s |" % (
            g, len(rs), len(ok), 100.0 * len(ok) / len(rs), med(ft), med(qs), med(ir), med([r.get("corner_p95") for r in ok]),
            med([r.get("aspect_p95") for r in ok]), med([r.get("t_total_ms", 0) / 1000.0 for r in rs])))
    return "\n".join(out)


def cmd_report(args):
    data = load(args[0])
    print("# QuadRemesher against Instant Meshes and QuadriFlow\n")
    print("Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).\n")
    for tool, rows in data.items():
        for r in rows:
            r["_size"] = size_class(r.get("in_tris", r.get("before_tris", 0)) or 0)
            r["_genus"] = genus_class(r.get("in_euler"))
        print("## %s\n\n%s\n\n%s\n\n%s\n" % (tool, table(rows, lambda r: "all"), table(rows, lambda r: r["_size"]), table(rows, lambda r: "genus " + r["_genus"])))


if __name__ == "__main__":
    cmds = {"run": cmd_run, "merge": cmd_merge, "report": cmd_report}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds:
        sys.exit(__doc__)
    cmds[sys.argv[1]](sys.argv[2:])
