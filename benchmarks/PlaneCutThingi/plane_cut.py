# Plane cuts on random Thingi10K files (driver of Program.cs, #3366). Nothing of the data is part of the repository: the models are fetched at run time
# into a directory outside it, and the rows hold ids, sizes, counts, verdicts and times only.
#
#   python3 plane_cut.py plan <dir> <cases.jsonl> [--count N] [--max-tris T] [--planes P] [--shard I --shards K]
#           N files in a SplitMix64 order (a prefix does not depend on N), the shard I of K; the metadata goes to <dir>
#   python3 plane_cut.py fetch <dir> <cases.jsonl>
#   python3 plane_cut.py run <cases.jsonl> <dir> <rows.jsonl> [--timeout S]     one process per model; rows also as "row| {json}"; resumes
#   python3 plane_cut.py summary <rows.jsonl | job.log>...
#   python3 plane_cut.py local <dir> [--count N] [--jobs J] [--max-tris T] [--planes P] [--timeout S]     all of it on your own machine (Windows too)
import argparse, csv, json, os, re, shutil, subprocess, sys, threading, time
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "WindingAgreementThingi"))      # (also under python3 -I)
import thingi_winding as tw
tp = tw.tp

SEED = 20261223
KNOWN = {"40118", "472122", "1514498", "140511", "239188", "42322", "196125", "59375", "97588", "116068"}      # the models the cut was developed on
ORDINARY = ("random", "axis")
TOOL = os.path.join(HERE, "bin", "Release", "net10.0", "PlaneCutThingi.dll")

def plan(d, out, count, max_tris, planes, shard, shards):
    files, meta = tp.file_list(d), os.path.join(d, "geometry_data.csv")
    tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta)
    with open(meta) as f:
        tris = {r["file_id"]: int(r["num_faces"] or 0) for r in csv.DictReader(f)}
    pool = tw.seeded([k for k in files if k not in KNOWN and tris.get(k, 0) <= max_tris], SEED)
    print(len(files) - len(pool), "of", len(files), "files left out (above", max_tris, "triangles, or the development sample)")
    with open(out, "w") as w:
        for k in pool[:count][shard::shards]:
            w.write(json.dumps({"case": k, "id": k, "planes": planes}) + "\n")

def measure(c, d, timeout, tool):
    t = time.time()
    try:
        p = subprocess.run(["dotnet", tool, tw.mesh_path(d, c["id"]), str(c["planes"]), str(timeout // 2)], capture_output=True, text=True, errors="replace", timeout=timeout)
        got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
        r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "error": what_failed(p)}
    except subprocess.TimeoutExpired:
        r = {"verdict": "timeout"}
    r.update({"case": c["case"], "id": c["id"], "wall_s": round(time.time() - t, 1)})
    return r

def what_failed(p):
    """the kind of the exception and the exit code: the text can hold local paths"""
    m = re.search(r"\b[A-Za-z.]*(?:Exception|Error)\b|[Ss]tack overflow|[Oo]ut of memory", p.stderr or "")
    return f"{m.group(0) if m else 'no exception text'}, exit code {p.returncode}"

def add_row(out, r):
    with open(out, "a") as f:
        f.write(json.dumps(r) + "\n")

def run(cases, d, out, timeout, tool):
    done = {r["case"] for r in tw.load_rows([out])} if os.path.exists(out) else set()
    for c in tw.load_cases(cases):
        if c["case"] in done:
            continue
        r = measure(c, d, timeout, tool)
        add_row(out, r)
        print("row| " + json.dumps(r), flush=True)

# ---- all steps on one machine ----

def step(cmd, cwd=None):
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, errors="replace")
    if p.returncode != 0:
        sys.exit("FAILED: " + " ".join(cmd) + "\n" + (p.stdout + p.stderr)[-3000:])
    return p.stdout.strip()

def run_parallel(cases, d, out, timeout, tool, jobs, measure_case=None):
    """every case without an answer, jobs at a time; then those that failed or were over the time limit or budget once more, alone (the load of the others must not decide).
    A case that failed or timed out is tried again at the next start; the last row of a case counts. measure_case: instead of measure (LostSurfaceRun)"""
    lock, stop = threading.Lock(), threading.Event()
    def rows():
        return {r["case"]: r for r in tw.load_rows([out])} if os.path.exists(out) else {}
    whole = list(rows().values())       # (a line cut off by a break would take the next row with it)
    with open(out + ".new", "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in whole)
    os.replace(out + ".new", out)
    def one(c):
        if stop.is_set():
            return
        r = (measure_case or measure)(c, d, timeout, tool)
        r["alone"], r["jobs"] = workers == 1, workers
        with lock:
            if stop.is_set():       # (Ctrl+C also ends the process of the case)
                return
            add_row(out, r)
            count[0] += 1
            left = (time.time() - start) / count[0] * (len(todo) - count[0])
            print(f"[{count[0]}/{len(todo)}] {r['id']}: {r['verdict']}, {r['wall_s']:.0f} s; about {left / 60:.0f} min left", flush=True)
    for workers, again in ((jobs, lambda r: r is None or r["verdict"] in ("timeout", "process failed")), (1, lambda r: r is None or not r.get("alone") and (r["verdict"] in ("timeout", "process failed") or r.get("truncated")))):
        have = rows()
        todo = [c for c in cases if again(have.get(c["case"]))]
        start, count = time.time(), [0]
        ex = ThreadPoolExecutor(workers)
        try:
            for f in [ex.submit(one, c) for c in todo]:
                f.result()
        except BaseException:
            stop.set()
            raise
        finally:
            ex.shutdown(wait=True)
    return rows()

def stay_awake():
    """Windows: no standby while this process runs"""
    if os.name == "nt":
        import ctypes
        ctypes.windll.kernel32.SetThreadExecutionState(0x80000001)      # ES_CONTINUOUS | ES_SYSTEM_REQUIRED

CORES_PER_JOB, MEMORY_PER_JOB = 2, 1.5e9      # (measured: a cut uses about two cores, a model of 92,000 triangles up to 0.73 GB)

def free_memory():
    """bytes that programs can still take, or None if the system does not tell"""
    try:
        if os.name == "nt":
            import ctypes
            class Status(ctypes.Structure):
                _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(n, ctypes.c_ulonglong) for n in ("total", "free", "total_page", "free_page", "total_virtual", "free_virtual", "extended")]
            s = Status(); s.length = ctypes.sizeof(s)
            return s.free if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s)) else None
        with open("/proc/meminfo") as f:
            return next(int(l.split()[1]) * 1024 for l in f if l.startswith("MemAvailable:"))
    except (OSError, StopIteration, ValueError, AttributeError):
        return None

def default_jobs(cores, free):
    """models at a time: as many as the cores and the free memory carry, one job's cores left for the person; 4 at most if the memory is unknown"""
    by_cores = ((cores or 4) - CORES_PER_JOB) // CORES_PER_JOB
    return max(1, min(by_cores, 4 if free is None else int(free // MEMORY_PER_JOB)))

def local(d, count, max_tris, planes, timeout, jobs):
    if not (1 <= count <= 3000 and 10 <= planes <= 200 and timeout >= 30 and jobs >= 1 and max_tris >= 12):
        sys.exit("count is 1 to 3000, planes 10 to 200, timeout at least 30, jobs at least 1, max-tris at least 12")
    if sys.version_info < (3, 8):
        sys.exit("Python 3.8 or newer is needed")
    for tool in ("git", "dotnet"):
        if not shutil.which(tool):
            sys.exit(f"{tool} is not installed or not on the PATH")
    if not re.search(r"^10\.", step(["dotnet", "--list-sdks"]), re.M):
        sys.exit("the .NET 10 SDK is not installed")
    if not tw.outside_repository(d):
        sys.exit("the directory must be outside the repository (models are never committed)")
    os.makedirs(d, exist_ok=True)
    if shutil.disk_usage(d).free < 3e9:
        sys.exit("3 GB of free disk space are needed")
    stay_awake()
    os.environ.update(DOTNET_CLI_TELEMETRY_OPTOUT="1", DOTNET_NOLOGO="1", DOTNET_SYSTEM_GLOBALIZATION_INVARIANT="1")
    commit = step(["git", "rev-parse", "HEAD"], HERE)
    if step(["git", "status", "--porcelain", "--untracked-files=no"], HERE):
        sys.exit("the checkout has changes: the result must belong to a commit")
    print("commit", commit, "-", jobs, "models at a time - building ...", flush=True)
    step(["dotnet", "build", os.path.join(HERE, "PlaneCutThingi.csproj"), "-c", "Release"], HERE)
    checks = step(["dotnet", TOOL, "canary"])
    print(checks + "\nfetching the models ...", flush=True)
    data, name = os.path.join(d, "data"), f"plane-cut-{commit[:8]}-{count}x{planes}-{max_tris}-{timeout}s"
    os.makedirs(data, exist_ok=True)
    cases = os.path.join(d, name + "-cases.jsonl")
    plan(data, cases, count, max_tris, planes, 0, 1)
    tw.fetch(data, cases)
    todo = tw.load_cases(cases)
    got = run_parallel(todo, data, os.path.join(d, name + "-rows.jsonl"), timeout, TOOL, jobs)
    result = os.path.join(d, name + "-result.jsonl")
    head = {"run": "plane-cut", "commit": commit, "canary": f"passed, {len(checks.splitlines())} checks", "count": count, "planes": planes, "max_tris": max_tris, "timeout_s": timeout,
            "jobs": jobs, "cores": os.cpu_count(), "system": "Windows" if os.name == "nt" else "Linux or macOS"}
    with open(result, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in [head] + [got[c["case"]] for c in todo if c["case"] in got])
    summary([result])
    print("\nRESULT FILE (ids, numbers and verdicts only): " + result)

def cell(rows, arm, kinds, word):
    return sum(n for r in rows for k, n in r.get("cells", {}).items() if k.split(" ")[0] == arm and k.split(" ")[2] == word and kinds(k.split(" ")[1]))

def summary(paths):
    rows = list({r["case"]: r for r in tw.load_rows(paths) if "case" in r}.values())
    ok = [r for r in rows if r["verdict"] == "ok"]
    groups = [("clean solids", [r for r in ok if r["solid"] and not r["defects"]]), ("closed, with crossings or other defects", [r for r in ok if r["solid"] and r["defects"]]),
              ("no solid (open, inside-out or badly oriented): right is to refuse", [r for r in ok if not r["solid"]])]
    print(f"## Plane cuts on {len(rows)} random Thingi10K files\n\nWithout a row: {len(rows) - len(ok)}. Stopped at the time budget: {sum(1 for r in ok if r.get('truncated'))}.")
    for name, part in groups:
        print(f"\n### {name}: {len(part)} models\n\n| cut | planes | right | wrong, reported as success | wrong, but marked | refused | models with a wrong result |\n|---|---|---|---|---|---|---|")
        for arm, title in (("plain", "`MeshPlaneCut` (one half)"), ("solid", "`SolidPlaneCut` (both halves)")):
            for label, kinds in (("ordinary", lambda k: k in ORDINARY), ("difficult", lambda k: k not in ORDINARY)):
                n = [cell(part, arm, kinds, w) for w in ("right", "wrong", "marked", "refused")]
                print(f"| {title} | {label}, {sum(n)} | {n[0]} | {n[1]} | {n[2]} | {n[3]} | {sum(1 for r in part if cell([r], arm, kinds, 'wrong'))} |")
    print(f"\nTest points that lay on the surface: {sum(r.get('points_redrawn', 0) for r in ok)} drawn again, {sum(r.get('points_unused', 0) for r in ok)} left out, in {sum(1 for r in ok if r.get('points_redrawn'))} models.")
    solids = [r for r in ok if r["solid"]]
    if solids:
        med = sorted(r["solid_ms"] for r in solids if "solid_ms" in r)
        slow = sorted((r for r in solids if "solid_max_ms" in r), key=lambda r: -r["solid_max_ms"])[:10]
        print(f"\nOf {sum(r['cuts'] for r in solids)} cuts of solids {sum(r['exact'] for r in solids)} needed the exact boolean; {sum(r['contacts'] for r in solids)} have a half that touches itself.")
        if med:
            print(f"Time per model, median of its cuts: median {med[len(med) // 2]} ms, largest {med[-1]} ms. Slowest cuts: " + ", ".join(f"{r['id']} ({r['tris']} triangles) {r['solid_max_ms'] / 1000:.1f} s" for r in slow))
        print(f"`MeshPlaneCut` halves that are right for the judge and marked all the same: {sum(r.get('plain_right_marked', 0) for r in solids)}.")
        silent = [(r["id"], b) for r in solids if not r["defects"] for b in r.get("plain_unmarked", [])]
        print(f"\n### Wrong halves of `MeshPlaneCut` without a mark, clean solids: {len(silent)}\n" + "".join(f"\n- {k}: {b}" for k, b in silent[:200]))
        bad = [(r["id"], b) for r in solids for b in r["bad"]]
        print(f"\n### Cuts of solids that are wrong or refused\n" + "".join(f"\n- {k}: {b}" for k, b in bad[:200]))
    for r in rows:
        if r["verdict"] != "ok":
            print(f"\n- {r['id']}: {r['verdict']} {r.get('error', '')}")

def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("dir"); p.add_argument("out")
    for name, default in (("count", 5), ("max-tris", 100000), ("planes", 20), ("shard", 0), ("shards", 1)):
        p.add_argument("--" + name, type=int, default=default)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=240); p.add_argument("--tool", default=TOOL)
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    p = sp.add_parser("local"); p.add_argument("dir")
    for name, default in (("count", 5), ("max-tris", 100000), ("planes", 20), ("timeout", 240), ("jobs", default_jobs(os.cpu_count(), free_memory()))):
        p.add_argument("--" + name, type=int, default=default)
    a = ap.parse_args()
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards or not tw.outside_repository(a.dir):
            sys.exit("shard must be in [0, shards) and the directory outside the repository")
        os.makedirs(a.dir, exist_ok=True)
        plan(a.dir, a.out, a.count, a.max_tris, a.planes, a.shard, a.shards)
    elif a.cmd == "fetch": tw.fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    elif a.cmd == "local": local(os.path.abspath(a.dir), a.count, a.max_tris, a.planes, a.timeout, a.jobs)
    else: summary(a.paths)

if __name__ == "__main__":
    main()
