# Real-data checks of the modules that were tested on procedural shapes only (geodesic distances, ARAP, biharmonic deformation, hole filling, TPMS lattices),
# measured by Program.cs (RealDataModulesThingi). Nothing of the data is part of the repository: the models are fetched at run time into a directory outside it;
# the rows hold ids, sizes, verdicts, ratios and defect classes only, and every row is also printed to the job log as "row| <json>".
#
#   python3 thingi_modules.py plan <cases.jsonl> [--modules m,m] [--count N] [--max-tris T] [--shard I --shards K] [--ids a,b,c]
#           the models of benchmarks/BooleanComparison/thingi-pairs/clean_models.csv (3236 closed manifold models without self-intersections) with at most T triangles
#           (default 60000; per module also at most MODULE_CAP) in a SplitMix64 order (seed 20261212; a prefix does not depend on N; N=0: all), one case per model and module,
#           shard I of K (round robin over the cases)
#   python3 thingi_modules.py fetch <dir> <cases.jsonl>     the models of the cases -> <dir>/meshes (huggingface)
#   python3 thingi_modules.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--budget S] [--deadline S] [--tool RealDataModulesThingi.dll]
#           one process per case, resumes; a case over the timeout gets the verdict "timeout"; budget = seconds per long step inside the case; deadline = seconds after which the cases left of the shard get the verdict "not run" (0: none)
#   python3 thingi_modules.py summary <file>...             per module: verdicts, defect classes with counts and the worst cases, metric percentiles
#           (files: rows jsonl or job logs with "row| " lines)
import argparse, csv, json, math, os, re, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))   # (also under python3 -I)
import thingi_pairs as tp

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SEED = 20261212
DEFAULT_MODULES = ("geodesic", "arap", "biharmonic", "holefill", "tpms")   # (the default of plan; the second set is asked for by name)
MODULES = DEFAULT_MODULES + ("remesh", "remesh_ext", "reduce_ext", "contour", "slice2d", "repair", "alphawrap_frame", "sweep", "sweep_planes", "convex", "reduce_parts", "exact2d", "sheets")   # (repair: the scanned-sets workflow, scanned_sets.py)
MODULE_CAP = {"geodesic": 200000, "arap": 60000, "biharmonic": 60000, "holefill": 100000, "tpms": 30000, "remesh": 150000, "remesh_ext": 150000, "reduce_ext": 150000, "contour": 60000, "slice2d": 200000, "repair": 200000, "alphawrap_frame": 20000, "sweep": 15000, "sweep_planes": 15000, "convex": 15000, "reduce_parts": 400000, "exact2d": 250000, "sheets": 200000}
DEFAULT_MAX_TRIS = 60000

def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def plan(out, modules, count, max_tris, shard, shards, ids=None):
    # (run branch: the Thingi10K models with at least two connected parts and at most 60,000 triangles, by its own metadata; id and triangle count only)
    import csv
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "several_parts.csv")) as f:
        tris = {r["id"]: int(r["tris"]) for r in csv.DictReader(f)}
    pool = seeded(list(tris), SEED)
    if ids:      # (a list of models: all of them, in the order given, whatever count says)
        unknown = [k for k in ids if k not in tris]
        if unknown:
            sys.exit(f"ids not in clean_models.csv: {unknown}")
        pool = list(ids)
    if count > 0:
        pool = pool[:count]
    cases = []
    for k in pool:
        for m in modules:
            if tris[k] <= min(max_tris, MODULE_CAP[m]):
                cases.append({"case": f"{k}-{m}", "id": k, "module": m, "tris": tris[k]})
    cases = cases[shard::shards]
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

def case_env(module):
    """the remesh module is a timing measurement: without tiered compilation the first run of a process is not slower than the later ones (it ran the first mode at tier 0, run 49140476691)"""
    env = dict(os.environ)
    if module in ("remesh", "remesh_ext", "reduce_ext", "reduce_parts", "sheets"):
        env["DOTNET_TieredCompilation"] = "0"
    return env

def exact2d(model, case_id, budget, timeout):
    """module exact2d: benchmarks/RealData2DBenchmark (2D triangulation and polygons against its own exact oracles) on one model.
    Its canary and its oracle self-test run first, once per process; a failure makes every row of the shard a defect."""
    proj = os.path.join(HERE, "..", "RealData2DBenchmark")
    dll = os.path.join(proj, "bin", "Release", "net10.0", "RealData2DBenchmark.dll")
    if not exact2d.checked:
        def passes(command):
            try:
                return subprocess.run(command, capture_output=True, timeout=600).returncode == 0
            except subprocess.TimeoutExpired:
                return False
        if not passes(["dotnet", "build", proj, "-c", "Release", "-f", "net10.0"]):
            exact2d.checked = ["build"]
        else:
            exact2d.checked = [c for c in ("canary", "selftest") if not passes(["dotnet", dll, c])] or ["ok"]
    if exact2d.checked != ["ok"]:
        return {"verdict": "defects", "defects": {"canary": 1}, "checks": exact2d.checked}
    p = subprocess.run(["dotnet", dll, "run", model, case_id, "rating", str(budget)], capture_output=True, text=True, timeout=timeout)
    lines = [l for l in p.stdout.splitlines() if l.startswith("{")]
    if p.returncode != 0 or not lines:
        return {"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or ""))[-200:]}
    r = json.loads(lines[-1])
    row = {k: r.get(k) for k in ("load_status", "total_cases", "total_ok", "total_empty", "total_refused", "total_defect", "total_exception", "total_timeout", "over_20s", "pow2_checked", "pow2_failed", "total_ms", "timed_out_budget")}
    row["failures"] = r.get("notable_failures", [])[:8]
    row["checks"] = exact2d.checked
    defects = {n: r[k] for n, k in (("oracle", "total_defect"), ("exception", "total_exception"), ("scale", "pow2_failed")) if r.get(k)}
    row["defects"] = defects
    row["verdict"] = "load-failed" if r.get("load_status") != "ok" else "defects" if defects else "timeout" if r.get("total_timeout") or r.get("timed_out_budget") else "refused" if r.get("total_refused") else "ok"
    return row

exact2d.checked = None

def run(cases, d, out, timeout, budget, tool, deadline_s=0):
    done = {r["case"] for r in load_rows([out])} if os.path.exists(out) else set()
    start = time.time()
    # (run branch) canary
    p = subprocess.run(["dotnet", tool, "canary-hollow", "holefill", "60"], capture_output=True, text=True, timeout=120)
    canary = json.loads(p.stdout.splitlines()[-1])
    print("canary|", json.dumps(canary), flush=True)
    # (a hollow ball that the surface over the hole crosses: a success with 4297 alone, refused with the line of 4331; 180 turned prisms the right way and 180 inside out)
    if not canary["old"]["ok"] or canary["new"]["ok"] or canary["prisms"][2:] != [0, 180] or canary["prisms"][0] < 5 or canary["prisms"][1] > 175:
        sys.exit("canary wrong")
    for c in load_cases(cases):
        if c["case"] in done:
            continue
        t0 = time.time()
        if deadline_s and t0 - start > deadline_s:      # (the job has a time limit: the cases left are reported as not run, not lost with the job)
            got = [{"verdict": "not run", "error": "shard deadline"}]
        elif c["module"] == "exact2d":
            try:
                got = [exact2d(mesh_path(d, c["id"]), str(c["id"]), budget, timeout)]
            except subprocess.TimeoutExpired:
                got = [{"verdict": "timeout", "timeout_s": timeout}]
            except FileNotFoundError:
                got = [{"verdict": "load-failed", "error": "model file missing"}]
        else:
            try:
                p = subprocess.run(["dotnet", tool, mesh_path(d, c["id"]), c["module"], str(budget)], capture_output=True, text=True, timeout=timeout, env=case_env(c["module"]))
                got = []
                for l in p.stdout.splitlines():
                    if l.startswith("{"):
                        try:
                            got.append(json.loads(l))
                        except ValueError:
                            pass
                if p.returncode != 0 or not got:
                    got = [{"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or ""))[-200:]}]   # (no local paths in logs)
            except subprocess.TimeoutExpired:
                got = [{"verdict": "timeout", "timeout_s": timeout}]
            except FileNotFoundError:
                got = [{"verdict": "load-failed", "error": "model file missing"}]
        for i, r in enumerate(got):
            case_name = c["case"] if i == 0 else (f"{c['case']}-{r['variant']}" if r.get("variant") else f"{c['case']}-{i}")
            r.update({"case": case_name, "id": c["id"], "module": c["module"], "tris_in": r.get("tris_in", c["tris"]), "wall_s": round(time.time() - t0, 1)})
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print("row| " + json.dumps(r), flush=True)

def num(r, k):
    try:
        x = float(r.get(k))
    except (TypeError, ValueError):
        return None
    return None if math.isnan(x) else x

def pct(a, q):
    a = sorted(a)
    return a[min(len(a) - 1, int(q * len(a)))] if a else float("nan")

# per module: the metric keys (suffix match over the row's keys is not used: names are exact; hole fill and tpms have per-config prefixes, listed by regex)
METRICS = {
    "sheets": [r"sheets", r"multi_share", r"wall_share", r"max_hits", r"build_ms", r"build_factor", r"query_us", r"query_k", r"query_factor", r"sheets_walls1e6", r"judge_s"],
    "geodesic": [r"heat_vs_poly_rel_p50", r"heat_vs_poly_rel_p99", r"heat_vs_poly_rel_max", r"heat_vs_poly_outside_band", r"poly_symmetry_rel", r"poly_ms", r"heat_ms"],
    "arap": [r"arap_rigid_err_over_diag", r"arap_rigid_energy", r"translation_err_over_diag", r"bend_flipped_share", r"bend_energy", r"bend_iterations", r"ms_arap_full"],
    "biharmonic": [r"translation_err_over_diag", r"bend_flipped_share", r"bend_max_move_over_handle", r"ms_biharmonic"],
    "holefill": [r"h\d+_[a-z]+_patch_to_orig", r"h\d+_[a-z]+_orig_to_patch", r"h\d+_[a-z]+_area_ratio", r"h\d+_[a-z]+_ms"],
    "tpms": [r"\w+_realized_over_target", r"\w+_outside_worst_cubes", r"\w+_ms"],
    "remesh": [r"(t[23]_)?(guard|noguard|guarded)_hausdorff_over_target", r"(t[23]_)?(guard|noguard|guarded)_ms2?", r"(t[23]_)?(guard|noguard|guarded)_tris"],
    "remesh_ext": [r"(pmp|noguard|budgeted)_hausdorff_over_target", r"pmp_tool_ms", r"(noguard|budgeted)_ms", r"(pmp|noguard|budgeted)_tris", r"(pmp|noguard|budgeted)_quality_(mean|min)"],
    "reduce_ext": [r"r\d+_(mo|red|redsafe)_hausdorff_over_diag", r"r\d+_mo_tool_ms", r"r\d+_(red|redsafe)_ms", r"r\d+_(mo|red|redsafe)_tris"],
    "contour": [r"(plain|adaptive)_iou", r"(plain|adaptive)_ms", r"(plain|adaptive)_tris"],
    "repair": [r"apply_s", r"tris_out", r"boundary_edges_in"],
    "slice2d": [r"clipper_inclusion_exclusion_err", r"clipper_ms", r"cdt\w*_ms", r"convexpart_\w*ms", r"points"],
    "alphawrap_frame": [r"hd_over_alpha", r"hd_control_over_alpha", r"hd_loss_ratio", r"tris_ratio", r"wrap_p_ms", r"wrap_c_ms"],
    "convex": [r"convex_ms", r"hulls"],
    "sweep_planes": [r"sweep_ms", r"tris_out", r"vol_ratio", r"contacts"],
    "sweep": [r"sweep_ms", r"tris_out", r"vol_ratio", r"cancelled_pairs", r"contacts"],
    "exact2d": [r"total_cases", r"total_refused", r"total_timeout", r"over_20s", r"pow2_checked", r"total_ms"],
    "reduce_parts": [r"parts", r"nested", r"runs", r"wrong_old", r"wrong_new", r"changed", r"jumps_refused", r"time_factor", r"old_ms", r"new_ms"],
}

def summary(paths):
    seen, rs = set(), []
    for r in load_rows(paths):
        if r.get("case") not in seen:
            seen.add(r.get("case")); rs.append(r)
    print(f"# Real-data module checks: {len(rs)} cases\n")
    for m in MODULES:
        mr = [r for r in rs if r.get("module") == m]
        if not mr:
            continue
        verdicts = {}
        for r in mr:
            verdicts[r.get("verdict")] = verdicts.get(r.get("verdict"), 0) + 1
        print(f"## {m}: {len(mr)} cases\n")
        print("verdicts: " + ", ".join(f"{k} {v} ({100.0 * v / len(mr):.1f} %)" for k, v in sorted(verdicts.items(), key=lambda x: -x[1])) + "\n")
        classes = {}
        for r in mr:
            d = r.get("defects") or {}
            for k, v in d.items():
                try: v = float(v)
                except (TypeError, ValueError): v = float("nan")
                classes.setdefault(k, []).append((v, r))
        if classes:
            print("| defect class | cases | share | worst value | worst cases (id, triangles, value) |")
            print("|---|---|---|---|---|")
            for k, xs in sorted(classes.items(), key=lambda x: -len(x[1])):
                xs.sort(key=lambda x: -(x[0] if not math.isnan(x[0]) else float("inf")))
                worst = "; ".join(f"{r['id']} ({r.get('tris_in', '')}) {v:.3g}" for v, r in xs[:5])
                print(f"| {k} | {len(xs)} | {100.0 * len(xs) / len(mr):.1f} % | {xs[0][0]:.3g} | {worst} |")
            print()
        ref = [r for r in mr if r.get("verdict") == "refused"]
        if ref:
            c = {}
            for r in ref:
                c[r.get("refused", "")] = c.get(r.get("refused", ""), 0) + 1
            print("refused (the library says no, with a reason): " + ", ".join(f"{k}: {v}" for k, v in sorted(c.items(), key=lambda x: -x[1])[:8]) + "\n")
        bad = [r for r in mr if r.get("verdict") in ("exception", "timeout", "process failed", "load-failed", "not run")]
        if bad:
            print("| id | triangles | verdict | detail |\n|---|---|---|---|")
            for r in sorted(bad, key=lambda r: r["id"])[:30]:
                print(f"| {r['id']} | {r.get('tris_in', '')} | {r['verdict']} | {r.get('error', r.get('timeout_s', ''))} |")
            print()
        keys = sorted({k for r in mr for k in r for pat in METRICS[m] if re.fullmatch(pat, k)})
        if keys:
            print("| metric | cases | p50 | p90 | p99 | max |\n|---|---|---|---|---|---|")
            for k in keys:
                xs = [x for x in (num(r, k) for r in mr) if x is not None]
                if xs:
                    print(f"| {k} | {len(xs)} | {pct(xs, .5):.3g} | {pct(xs, .9):.3g} | {pct(xs, .99):.3g} | {max(xs):.3g} |")
            print()
        if m == "sweep":
            c_rows = [r for r in mr if (num(r, "contacts") or 0) > 0]
            if c_rows:
                ok_c = sum(1 for r in c_rows if r.get("verdict") == "ok")
                pure_c = sum(1 for r in c_rows if r.get("pure_touch"))
                cr_zero = sum(1 for r in c_rows if r.get("crossings") == 0)
                cr_chk = sum(1 for r in c_rows if (num(r, "crossings") if r.get("crossings") is not None else -1) >= 0)
                mis_c = sum(int(num(r, "oracle_mismatches") or 0) for r in c_rows)
                chk_c = sum(int(num(r, "oracle_checked") or 0) for r in c_rows)
                max_c = int(max(num(r, "contacts") or 0 for r in c_rows))
                print("| subset | cases | ok | max contacts | pure_touch | crossings=0 | oracle mismatches |")
                print("|---|---:|---:|---:|---:|---:|---:|")
                print(f"| contacts > 0 | {len(c_rows)} | {ok_c} | {max_c} | {pure_c} | {cr_zero}/{cr_chk} | {mis_c}/{chk_c} |\n")
    wrong = [r for r in rs if "canary" in (r.get("defects") or {})]
    if wrong:
        print(f"**The run is invalid: a canary was wrong in {len(wrong)} of {len(rs)} rows.**")
    return 1 if wrong else 0

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--modules", default=",".join(DEFAULT_MODULES)); p.add_argument("--count", type=int, default=0)
    p.add_argument("--max-tris", type=int, default=DEFAULT_MAX_TRIS); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1); p.add_argument("--ids", default="")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out")
    p.add_argument("--timeout", type=int, default=300); p.add_argument("--budget", type=int, default=60); p.add_argument("--deadline", type=int, default=0)
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "RealDataModulesThingi.dll"))
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards:
            sys.exit("shard must be in [0, shards)")
        mods = [x for x in a.modules.split(",") if x]
        if not mods or any(x not in MODULES for x in mods):
            sys.exit(f"modules must be a comma list of {MODULES}")
        plan(a.out, mods, a.count, a.max_tris, a.shard, a.shards, [x for x in a.ids.split(',') if x])
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.budget, a.tool, a.deadline)
    else: sys.exit(summary(a.paths))

if __name__ == "__main__":
    main()
