# Runs mesh boolean implementations on the same inputs and evaluates all results the same way.
# Usage: python3 compare.py <inputs> <out.jsonl> [--methods ours,cgal_epick,...] [--timeout 300] [-j 1] [--class NAME]
# <inputs> is one of
#   - a directory or a list file of meshes: each mesh A with a rotated, shifted copy B (BooleanComparison
#     export), data class --class (default thingi10k);
#   - a .jsonl manifest of cases (written by the scripts in data/ and by BooleanComparison synth), one object per
#     line with "class", "name" and one of: "mesh" (A with a rotated, shifted copy), "a" + "b" (two meshes as
#     given), "case" (a directory with A.off, B.off, info.json) or "sequence" (a directory with an Open Boolean
#     Benchmark request.json and info.json: a list of booleans, of which the final result is evaluated).
#     "thingi_pair" (class thingi-pairs: [meshA, meshB, qx, qy, qz, qw, tx, ty, tz]: both meshes normalized to the unit
#     box, B rotated and translated; data/thingi_pairs.py writes these manifests),
#     "thingi_contact" (class thingi-contact: [meshA, meshB, variant, axis, sign, param]: B placed against A by an exact
#     translation or reflection; data/thingi_contact.py writes these manifests).
# --resume: cases that have a result row for every requested method in the output file are skipped, so an
# interrupted run continues where it stopped (the file is appended to).
# Results are evaluated by BooleanComparison eval (closedness, manifoldness, exact self-intersections, volume
# identities, analytically known volumes) and deleted.
# Each run gets a status: ok, rejected (the tool refuses the input), failed (the tool reports a failure on an
# accepted input), crash (abnormal termination), timeout.
# Tool locations: environment variables CGAL_BOOL, CHERCHI_BOOL, MANIFOLD_PYTHON, GEOGRAM_BOOL (see README.md). Method ours runs
# ExactMeshBoolean with AllowOpenMeshes (as the benchmark always has), ours_closed with the library default (open inputs refused).
# ours_nary (union chains, the n-ary family, only): the same chain as ONE n-ary ExactMeshBoolean union (one arrangement, obb --nary).
# The imprint methods (README.md, "Imprint: ExactMeshImprint against MeshMeshCut"): exact_imprint and float_cut run the operations
# a_by_b and b_by_a (the curves of B cut into A, and of A into B), exact_union and float_union the operation union; the tool reports
# the checks of the result itself (BooleanComparison imprint), so eval is not run for them. A thrown exception is the status
# exception.
import argparse, json, os, shutil, subprocess, sys, tempfile, time
from concurrent.futures import ThreadPoolExecutor

here = os.path.dirname(os.path.abspath(__file__))
# BOOLCMP_TOOL: a copy of the built tool (so that rebuilding the library during a run does not mix versions)
tool = ["dotnet", os.environ.get("BOOLCMP_TOOL", os.path.join(here, "bin/Release/net10.0/BooleanComparison.dll"))]
manifold = [os.environ.get("MANIFOLD_PYTHON", "python3"), os.path.join(here, "external/manifold_bool.py")]
OPS = ["union", "intersection", "difference"]
IMPRINT_OPS = {"exact_imprint": ["a_by_b", "b_by_a"], "float_cut": ["a_by_b", "b_by_a"], "exact_union": ["union"], "float_union": ["union"]}

def ops_of(method):
    return IMPRINT_OPS.get(method, OPS)
# error messages of the tools that mean: the input is refused (not a failure on an accepted input)
REJECT = ["input not closed", "not closed (every edge used equally often", "input self-intersects", "does not bound a volume", "read failed", "input not manifold",
          "input meshes must be closed", "non-finite coordinates", "invalid_input"]

def commands(method, op, a, b, out):
    if method in IMPRINT_OPS:
        return tool + ["imprint", a, b, method, op]
    if method in ("ours", "ours_closed"):
        # (ours_closed: the library default, open inputs refused; ours: AllowOpenMeshes, as the benchmark has always run it)
        return tool + ["run", a, b, op, out + ".off"]
    if method == "ours_labels":
        # PreserveTriangleGroups + TrackFaceProvenance next to the plain run, labels of #2709 (LabelRun.cs); writes no result file
        return tool + ["run-labels", a, b, op]
    if method in ("pipeline", "pipeline_cad"):
        # SolidBooleanPipeline (input repair, exact boolean, reduction, final check); pipeline_cad: InputGrid relative to the model size
        return tool + ["run-pipeline", a, b, op, out + ".off", "cad" if method == "pipeline_cad" else "default"]
    if method in ("cgal_epick", "cgal_epeck"):
        return [os.environ["CGAL_BOOL"], method.split("_")[1], op, a, b, out + ".off"]
    if method == "geogram":
        return [os.environ["GEOGRAM_BOOL"], op, a, b, out + ".off"]
    if method == "cherchi":
        return [os.environ["CHERCHI_BOOL"], {"difference": "subtraction"}.get(op, op), a, b, out + ".obj"]
    if method == "manifold":
        return manifold + [op, a, b, out + ".off"]
    raise ValueError(method)

def status_of(res, returncode):
    if res.get("ok"):
        return "ok"
    err = str(res.get("error") or "")
    if res.get("exception"):
        return "exception"
    if any(s in err for s in REJECT):
        return "rejected"
    # a tool that ends normally and reports why is a failure; a signal, an exception or exit code without a
    # report of the tool is a crash
    return "failed" if returncode == 0 and err else "crash"

def execute(cmd, timeout, env=None):
    t0 = time.perf_counter()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)
    except subprocess.TimeoutExpired as e:
        # the output printed until the timeout (the imprint methods print a line when the operation has ended)
        out = e.stdout or b""
        return None, out.decode(errors="replace") if isinstance(out, bytes) else out
    return p, round((time.perf_counter() - t0) * 1000)

def parse_json_line(text):
    res = None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("{") and ('"ms"' in line or '"ok"' in line):
            try:
                res = json.loads(line)
            except ValueError:
                pass
    return res

def run_one(method, op, d, timeout):
    out = os.path.join(d, f"{method}_{op}")
    env = dict(os.environ, BOOLCMP_ALLOW_OPEN="0") if method == "ours_closed" else None
    p, wall = execute(commands(method, op, os.path.join(d, "A.off"), os.path.join(d, "B.off"), out), timeout, env)
    if p is None:
        done = parse_json_line(wall or "") if method in IMPRINT_OPS else None
        if done and done.get("stage") == "op":
            # the operation ended (its ms and ok are known); the checks of its input and result ran out of time
            return {"ms": done.get("ms"), "ok": done.get("ok"), "error": "timeout in the result checks", "status": "check_timeout"}
        if done:
            # the final line was printed, the process did not exit in time: the result is complete
            done["status"] = status_of(done, 0)
            return done
        return {"ok": False, "error": "timeout", "status": "timeout"}
    # the tools print one JSON line with ms (cherchi on stderr)
    res = parse_json_line(p.stdout + "\n" + p.stderr)
    if res is not None and res.get("stage") == "op":
        # the operation ended but the checks of its input and result did not (an exception or the process died): never "ok"
        return {"ms": res.get("ms"), "ok": False, "wall_ms": wall, "status": "check_crash",
                "error": f"result checks did not finish: exit {p.returncode}: {p.stderr.strip()[-200:]}"}
    if res is None:
        res = {"ok": p.returncode == 0, "error": None if p.returncode == 0 else f"exit {p.returncode}: {p.stderr.strip()[-200:]}"}
    if method == "cherchi":
        res["ok"] = p.returncode == 0 and os.path.exists(out + ".obj")
        if not res["ok"] and not res.get("error"):
            res["error"] = f"exit {p.returncode}: {p.stderr.strip()[-200:]}"
    res["wall_ms"] = wall
    res["status"] = status_of(res, p.returncode)
    # ours: what the rounding stage dropped (ExactMeshBoolean.Rounding.RemovedComponents / RemovedTriangles, SafeRounding): it tells
    # an empty result that was removed by the rounding from a really empty one (README.md, "Thingi10K pairs with exact contact")
    counts = res.get("counts") if isinstance(res.get("counts"), dict) else None
    if counts and "rounding_removed_components" in counts:
        res["removed_components"] = counts["rounding_removed_components"]
        res["removed_triangles"] = counts.get("rounding_removed_triangles", 0)
    return res

# --- sequences: an Open Boolean Benchmark request, of which the result of the last operation is evaluated

KINDS = {"boolean-union": "union", "boolean-intersection": "intersection", "boolean-difference": "difference"}

def run_sequence(method, request, d, timeout):
    """Runs all operations; writes <method>_final.(off|obj) to d. ours, ours_nary and manifold run the request in memory
    (Open Boolean Benchmark runners), CGAL and Geogram the list format of cgal_bool seq in memory, Cherchi et al. one process per
    boolean."""
    ops = request["runs"][0]["operations"]
    final = os.path.join(d, f"{method}_final")
    t0 = time.perf_counter()
    if method in ("ours", "ours_nary", "manifold"):
        req = json.loads(json.dumps(request))
        outdir = os.path.join(d, method + "_out")
        os.makedirs(outdir)
        req["runs"][0]["out_dir"] = outdir
        rq, rs = os.path.join(d, method + "_request.json"), os.path.join(d, method + "_result.json")
        json.dump(req, open(rq, "w"))
        cmd = (tool + ["obb"] if method.startswith("ours") else manifold + ["obb"]) + ["--request", rq, "--result", rs, "--write-last-only"]
        if method == "ours_nary":
            cmd.append("--nary")   # the union chain as one n-ary ExactMeshBoolean union (one arrangement)
        p, wall = execute(cmd, timeout)
        res = {"done": 0}
        if p is None:
            res.update(ok=False, error="timeout", status="timeout")
            if os.path.exists(rs):   # flushed during the run: how far it got
                run = json.load(open(rs))["runs"][0]
                res["done"] = sum(1 for o in run["ops"] if "operation_ms" in o and o["status"] == "success")
        elif not os.path.exists(rs):
            res.update(ok=False, error=f"exit {p.returncode}: {p.stderr.strip()[-200:]}", status="crash")
        else:
            run = json.load(open(rs))["runs"][0]
            res["done"] = sum(1 for o in run["ops"] if "operation_ms" in o and o["status"] == "success")
            res["ms"] = round(sum(o.get("operation_ms", 0) for o in run["ops"]))
            res["passes"] = sum(1 for o in run["ops"] if o.get("operation_ms", 0) > 0)   # the arrangements run: one per boolean, one for ours_nary
            res["ok"] = run["status"] == "success"
            res["error"] = next((o.get("error") or o["status"] for o in run["ops"] if o["status"] != "success"), None)
            # protocol status: invalid_input = the input is refused, crash = exception or abnormal end
            res["status"] = {"success": "ok", "invalid_input": "rejected", "crash": "crash"}.get(run["status"], "failed")
            if res["ok"]:
                last = run["ops"][-1]["file"]
                shutil.move(last, final + os.path.splitext(last)[1])
    elif method in ("cgal_epick", "cgal_epeck", "geogram"):
        lines = [f"load {o['path']}" if o["op"] == "load-mesh" else f"{KINDS[o['op']]} {o['args'][0]} {o['args'][1]}" for o in ops]
        fops = os.path.join(d, method + "_ops.txt")
        open(fops, "w").write("\n".join(lines) + "\n")
        cmd = [os.environ["GEOGRAM_BOOL"], "seq"] if method == "geogram" else [os.environ["CGAL_BOOL"], method.split("_")[1], "seq"]
        p, wall = execute(cmd + [fops, final + ".off"], timeout)
        if p is None:
            res = {"ok": False, "error": "timeout", "status": "timeout"}
        else:
            res = parse_json_line(p.stdout) or {"ok": False, "error": f"exit {p.returncode}: {p.stderr.strip()[-200:]}"}
            res["status"] = status_of(res, p.returncode)
    elif method == "cherchi":
        files, ms, done, res = {}, 0, 0, None
        deadline = time.perf_counter() + timeout
        for i, o in enumerate(ops):
            if o["op"] == "load-mesh":
                files[i] = o["path"]
                continue
            out = os.path.join(d, f"cherchi_op{i}.obj")
            remaining = deadline - time.perf_counter()
            p, _ = execute([os.environ["CHERCHI_BOOL"], {"difference": "subtraction"}.get(KINDS[o["op"]], KINDS[o["op"]]),
                            files[o["args"][0]], files[o["args"][1]], out], max(remaining, 1)) if remaining > 0 else (None, None)
            if p is None:
                res = {"ok": False, "error": "timeout", "status": "timeout"}
                break
            if p.returncode != 0 or not os.path.exists(out):
                res = {"ok": False, "error": f"exit {p.returncode}: {p.stderr.strip()[-200:]}", "status": "crash"}
                break
            ms += (parse_json_line(p.stderr) or {}).get("ms", 0)
            done += 1
            for x in o["args"]:   # intermediate results are not needed any more
                if files[x].startswith(d) and x != i:
                    os.remove(files[x])
            files[i] = out
        if res is None:
            shutil.move(files[len(ops) - 1], final + ".obj")
            res = {"ok": True, "status": "ok"}
        res["ms"], res["done"] = ms, done
    else:
        raise ValueError(method)
    res["wall_ms"] = round((time.perf_counter() - t0) * 1000)
    return res

def evaluate(d, methods, case, info, runs, ops):
    evals = {}
    # the imprint methods report their checks themselves
    lines = subprocess.run(tool + ["eval", d], capture_output=True, text=True, timeout=3600).stdout.splitlines() \
        if any(m not in IMPRINT_OPS for m in methods) else []
    for line in lines:
        if line.startswith("{"):
            r = json.loads(line)
            evals[r["method"]] = r
    rows = []
    for m in methods:
        r = {"class": case["class"], "file": case["name"], "method": m, "ops": ops_of(m) if ops is OPS else ops, "input": info}
        for op in r["ops"]:
            for k, v in runs[m][op].items():
                r[f"{op}_{k}"] = v
        r.update({k: v for k, v in evals.get(m, {}).items() if k not in ("file", "method")})
        rows.append(r)
    return rows

def pair_features(d):
    """the cheap pre-run features of the placed pair A.off, B.off (BooleanComparison pair-features; the strata of
    docs/internal/design/BOOLEAN_BENCHMARK_STRATIFICATION.md), stored in the row's input; BOOLCMP_FEATURES=0 turns them off"""
    if os.environ.get("BOOLCMP_FEATURES", "1") == "0":
        return None
    try:
        e = subprocess.run(tool + ["pair-features", d], capture_output=True, text=True, timeout=600)
        return json.loads(e.stdout.strip().splitlines()[-1])
    except Exception as ex:          # (a feature failure never fails the case)
        return {"error": repr(ex)[:200]}

def place(case, d):
    """writes the inputs A.off, B.off of a pairwise case into d and returns its info (RuntimeError if the export refuses it)"""
    if "case" in case:
        for f in ("A.off", "B.off", "info.json"):
            shutil.copy(os.path.join(case["case"], f), d)
        with open(os.path.join(d, "info.json")) as f:
            return json.load(f)
    if "thingi_contact" in case:
        cmd, limit = tool + ["thingi-contact"] + case["thingi_contact"][:2] + [d] + case["thingi_contact"][2:], 3600
    elif "thingi_pair" in case:
        cmd, limit = tool + ["thingi-pair"] + case["thingi_pair"][:2] + [d] + case["thingi_pair"][2:], 3600
    else:
        cmd, limit = tool + (["export", case["mesh"], d] if "mesh" in case else ["pair", case["a"], case["b"], d]), 1800
    e = subprocess.run(cmd, capture_output=True, text=True, timeout=limit)
    info = json.loads(e.stdout.strip().splitlines()[-1])
    if "error" in info:
        raise RuntimeError(info["error"])
    return info

def process(case, methods, timeout):
    d = tempfile.mkdtemp(prefix="boolcmp_")
    try:
        if "sequence" in case:
            info = json.load(open(os.path.join(case["sequence"], "info.json")))
            shutil.copy(os.path.join(case["sequence"], "info.json"), d)
            request = json.load(open(os.path.join(case["sequence"], "request.json")))
            for o in request["runs"][0]["operations"]:
                if o["op"] == "load-mesh":
                    o["path"] = os.path.join(case["sequence"], o["path"])
            # (ours_closed has no sequence form: the Open Boolean Benchmark protocol runs ours with open inputs allowed, and the sequences are
            # closed, so ours stands for both; run 48702608172 lost all 7 chain and n-ary cases on a ValueError for it)
            # (ours_nary is a method of the union chains only: the n-ary family, not the chain family with its differences)
            union_chain = all(o["op"] in ("load-mesh", "boolean-union") for o in request["runs"][0]["operations"])
            methods = [m for m in methods if m != "ours_closed" and (m != "ours_nary" or union_chain)]
            runs = {m: {"final": run_sequence(m, request, d, timeout)} for m in methods}
            return evaluate(d, methods, case, info, runs, ["final"])
        methods = [m for m in methods if m != "ours_nary"]   # (a method of the union chains only)
        info = place(case, d)
        info["features"] = pair_features(d)
        runs = {m: {op: run_one(m, op, d, timeout) for op in ops_of(m)} for m in methods}
        return evaluate(d, methods, case, info, runs, OPS)
    except Exception as ex:
        return [{"class": case["class"], "file": case["name"], "method": "export", "error": repr(ex)}]
    finally:
        shutil.rmtree(d, ignore_errors=True)

def read_cases(inputs, cls):
    if inputs.endswith(".jsonl"):
        return [json.loads(l) for l in open(inputs) if l.strip()]
    if os.path.isdir(inputs):
        meshes = sorted(os.path.join(inputs, f) for f in os.listdir(inputs))
    else:
        meshes = [l.strip() for l in open(inputs) if l.strip()]
    return [{"class": cls, "name": os.path.basename(m), "mesh": m} for m in meshes]

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs")
    ap.add_argument("out")
    ap.add_argument("--methods", default="ours,cgal_epick,cgal_epeck,cherchi,manifold")
    ap.add_argument("--timeout", type=int, default=300, help="seconds per boolean, or per sequence")
    ap.add_argument("-j", type=int, default=1)
    ap.add_argument("--class", dest="cls", default="thingi10k", help="data class of a list or directory of meshes")
    ap.add_argument("--resume", action="store_true", help="run per case only the methods the output file has no result of")
    ap.add_argument("--only", help="comma-separated case names to run")
    args = ap.parse_args()
    cases = read_cases(args.inputs, args.cls)
    if args.only:
        cases = [c for c in cases if c["name"] in args.only.split(",")]
    methods = args.methods.split(",")
    if args.resume and os.path.exists(args.out):
        have = {}
        with open(args.out, "rb+") as f:    # a line cut off by an interrupted run: end it, so that the next row starts a new line
            data = f.read()
            if data and not data.endswith(b"\n"):
                f.write(b"\n")
        for l in open(args.out):
            try:
                r = json.loads(l)
            except ValueError:
                continue                   # ... and ignore it (its case runs again)
            have.setdefault((r["class"], r["file"]), set()).add(r["method"])
        # per case only the methods without a row (a run cut off between two methods, or a method added later)
        todo = [(c, [m for m in methods if m not in have.get((c["class"], c["name"]), set())]) for c in cases]
        todo = [(c, ms) for c, ms in todo if ms]
        print(f"resume: {len(cases) - len(todo)} cases finished, {len(todo)} to run", flush=True)
    else:
        todo = [(c, methods) for c in cases]
    with open(args.out, "a") as f, ThreadPoolExecutor(args.j) as ex:
        for rows in ex.map(lambda cm: process(cm[0], cm[1], args.timeout), todo):
            for r in rows:
                f.write(json.dumps(r) + "\n")
            f.flush()
            print(rows[0].get("class"), rows[0].get("file"), flush=True)
