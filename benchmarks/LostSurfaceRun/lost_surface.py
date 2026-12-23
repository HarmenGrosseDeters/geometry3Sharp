# The lost-surface mark on real files (#3248), measured by Program.cs (LostSurfaceRun). The models are fetched into a
# directory outside the repository and never committed; the rows hold ids, shares, counts and times only, and are also printed as "row| <json>".
#
#   python3 -I lost_surface.py plan <cases.jsonl> --set thingi|web|both [--count N] [--first ROW] [--max-tris T] [--shard I --shards K]
#           thingi: the self-intersecting models of Thingi10K up to T triangles, in the order of thingi_fidelity.py (seed 20261211)
#           web: demos/PrintPrep/data/web_random_order.csv from row ROW on (1-based, default 1201: no earlier test of #3248 has read those rows)
#           both: N of each, alternating (the list of the registered check of the mark)
#           the canaries come first in every shard
#   python3 -I lost_surface.py fetch <dir> <cases.jsonl>
#   python3 -I lost_surface.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool LostSurfaceRun.dll]     one process per case, resumes
#   python3 -I lost_surface.py summary <file>...     rows files or logs with "row| " lines; exit code 1 if a canary is missing or wrong, or a file has no row
#   python3 -I lost_surface.py local <dir> [--count N] [--jobs J] [--timeout S] [--trial]     all of it on your own machine (Windows too), jobs from its free memory and cores
import argparse, csv, http.client, json, math, os, re, shutil, statistics, subprocess, sys, time, urllib.error, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RepairFidelityThingi"))
sys.path.insert(1, os.path.join(ROOT, "benchmarks", "PlaneCutThingi"))
import plane_cut as pc
import thingi_fidelity as tf
tp = tf.tp

WEB = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
WEB_LIST = os.path.join(ROOT, "demos", "PrintPrep", "data", "web_random_order.csv")
CANARIES = ["canary-wall", "canary-soup", "canary-tube", "canary-part"]
ARMS = ["def", "grid"]
TOOL = os.path.join(HERE, "bin", "Release", "net10.0", "LostSurfaceRun.dll")
# files of the lists that a trial has read: left out, the next of the list take their place. A new trial (--trial) reads only these
USED = {"68381", "265204", "73134", "44061", "42323", "56103", "81109", "42892", "08b49a46", "fab4d4d4", "8c660600", "cdbbb772", "b6bdb5ef", "35c7df10",
        "62259723", "96d007a2"}
# canary-part, further planted results: lost of judged closed parts, and hollows
PLANTED = {"beside_sheet": "1 of 1, 0", "beside_sheet_kept": "0 of 1, 0", "tiny": "1 of 1, 0", "hollow_kept": "0 of 1, 1", "hollow_open": "0 of 0, 0", "left_40": "1 of 1, 0", "left_60": "0 of 1, 0", "far_apart": "1 open", "left_out": "1 judged, 1 thin, 1 hollow, 1 joined"}
GONE = 0.01     # nothing is gone: at most this share of the visible surface, and no closed part
LOST = 0.02     # a clear loss: twice the share of the mark, which is of all surface at fixed samples (the judge: of the visible one at random points)


def plan(out, which, count, first, max_tris, shard, shards, trial=False):
    if which == "both":
        pool = [c for pair in zip(models("thingi", count, first, max_tris, trial), models("web", count, first, max_tris, trial)) for c in pair]
    else:
        pool = models(which, count, first, max_tris, trial)
    for n, c in enumerate(pool):     # (the place in the whole list: the registered count goes by it, also where the list ran in parts)
        c["n"], c["of"] = n, len(pool)
    cases = [{"case": c, "set": "canary", "id": c, "n": -1, "of": len(pool)} for c in CANARIES] + pool[shard::shards]
    with open(out, "w") as f:
        for c in cases:
            f.write(json.dumps(c) + "\n")
    print(len(cases) - len(CANARIES), "models and", len(CANARIES), "canaries")


def models(which, count, first, max_tris, trial=False):
    if which == "thingi":
        tris = {k: n for k, n, _ in tp.read_selfint()}
        return [{"case": k, "set": which, "id": k} for k in tf.seeded([k for k in tris if tris[k] <= max_tris], tf.SEED) if (k in USED) == trial][:count]
    with open(WEB_LIST, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return [{"case": r["file_id"][:8], "set": which, "id": r["file_id"], "path": r["path"]} for r in rows[first - 1:] if (r["file_id"][:8] in USED) == trial][:count]


def web_file(d, c):
    return os.path.join(d, "web", c["id"] + ".glb")


def fetch(d, cases):
    if not tf.outside_repository(d):
        sys.exit("fetch: use a directory outside the repository (models are never committed)")
    todo = tf.load_cases(cases)
    os.makedirs(os.path.join(d, "web"), exist_ok=True)
    thingi = [c["id"] for c in todo if c["set"] == "thingi"]
    if thingi:
        files = tp.file_list(d)
        for k in thingi:
            tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k])))
    missing = 0
    for c in todo:
        if c["set"] != "web" or os.path.exists(web_file(d, c)):
            continue
        for attempt in range(6):
            try:
                with urllib.request.urlopen(WEB + c["path"], timeout=120) as r, open(web_file(d, c) + ".part", "wb") as f:
                    shutil.copyfileobj(r, f)
                    if r.headers.get("Content-Length") and f.tell() != int(r.headers["Content-Length"]):
                        raise http.client.IncompleteRead(b"")
                os.replace(web_file(d, c) + ".part", web_file(d, c))
                break
            except urllib.error.HTTPError as e:
                if e.code != 429:
                    break
                time.sleep(int(e.headers.get("Retry-After") or 120))     # (the server allows 500 requests in 5 minutes)
            except (OSError, http.client.HTTPException):     # (no connection, a stall or a short read; a file that stays away is reported as not fetched)
                time.sleep(5)
        missing += not os.path.exists(web_file(d, c))
        time.sleep(1.5)
    print(len(todo) - len(CANARIES), "models,", missing, "not fetched")


def run(cases, d, out, timeout, tool):
    done = {r["case"] for r in tf.load_rows([out])} if os.path.exists(out) else set()
    for c in tf.load_cases(cases):
        if c["case"] in done:
            continue
        r = measure(c, d, timeout, tool)
        pc.add_row(out, r)
        print("row| " + json.dumps(r), flush=True)


def measure(c, d, timeout, tool):
    t0 = time.time()
    try:
        what = c["case"] if c["set"] == "canary" else tf.mesh_path(d, c["id"]) if c["set"] == "thingi" else web_file(d, c)
        if c["set"] == "web" and not os.path.exists(what):
            raise FileNotFoundError()
        p = subprocess.run(["dotnet", tool, what], capture_output=True, text=True, timeout=timeout)
        got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
        r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "returncode": p.returncode}
    except FileNotFoundError:
        r = {"verdict": "not fetched"}
    except subprocess.TimeoutExpired as e:
        err = e.stderr.decode("utf-8", "replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
        r = {"verdict": "timeout", "timeout_s": timeout, "arms_done": err.count("arm_done")}
    r.update({"case": c["case"], "id": c["id"], "n": c["n"], "of": c["of"], "set": c["set"], "wall_s": round(time.time() - t0, 1)})
    return r


# ---- all steps on one machine ----

def free_memory_gb():
    """the memory a new process can use, in GB; 0 if the system does not say"""
    if os.name == "nt":
        import ctypes
        class Status(ctypes.Structure):
            _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong)] + [(n, ctypes.c_ulonglong) for n in (
                "ullTotalPhys", "ullAvailPhys", "ullTotalPageFile", "ullAvailPageFile", "ullTotalVirtual", "ullAvailVirtual", "ullAvailExtendedVirtual")]
        s = Status()
        s.dwLength = ctypes.sizeof(s)
        return s.ullAvailPhys / 1024 ** 3 if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s)) else 0
    try:
        with open("/proc/meminfo") as f:
            return next(int(l.split()[1]) for l in f if l.startswith("MemAvailable:")) / 1024 ** 2
    except (OSError, StopIteration):
        return 0


def jobs_for(cores, free_gb):
    """4 cores and 3 GB for each job; 4 cores and 2 GB stay free for the person at the machine. At least 1"""
    return max(1, min((cores - 4) // 4, int((free_gb - 2) / 3)))


def local(d, count, timeout, jobs, trial):
    for tool in ("git", "dotnet"):
        if not shutil.which(tool):
            sys.exit(f"{tool} is not installed or not on the PATH")
    if not re.search(r"^10\.", pc.step(["dotnet", "--list-sdks"]), re.M):
        sys.exit("the .NET 10 SDK is not installed")
    if not tf.outside_repository(d):
        sys.exit("the directory must be outside the repository (models are never committed)")
    if not (1 <= count <= 400 and timeout >= 30 and (jobs is None or jobs >= 1)):
        sys.exit("count is 1 to 400, timeout at least 30, jobs at least 1")
    os.makedirs(d, exist_ok=True)
    if shutil.disk_usage(d).free < 5e9:
        sys.exit("5 GB of free disk space are needed")
    cores, free = os.cpu_count() or 4, free_memory_gb()
    jobs = jobs or jobs_for(cores, free)
    print(f"{cores} threads, {free:.0f} GB of free memory: {jobs} files at a time", flush=True)
    pc.stay_awake()
    os.environ.update(DOTNET_CLI_TELEMETRY_OPTOUT="1", DOTNET_NOLOGO="1", DOTNET_SYSTEM_GLOBALIZATION_INVARIANT="1")
    commit = pc.step(["git", "rev-parse", "HEAD"], HERE)
    if pc.step(["git", "status", "--porcelain", "--untracked-files=no"], HERE):
        sys.exit("the checkout has changes: the result must belong to a commit")
    print("commit", commit, "- building ...", flush=True)
    pc.step(["dotnet", "build", os.path.join(HERE, "LostSurfaceRun.csproj"), "-c", "Release"], HERE)
    if jobs > 1:
        os.environ["DOTNET_PROCESSOR_COUNT"] = "4"
    data, name = os.path.join(d, "data"), f"lost-surface-{commit[:8]}-{'trial' if trial else count}-{timeout}s"
    cases, rows = (os.path.join(d, f"{name}-{x}.jsonl") for x in ("cases", "rows"))
    plan(cases, "both", 2 if trial else count, 1201, 200000, 0, 1, trial)
    todo = tf.load_cases(cases)
    canaries = [c for c in todo if c["set"] == "canary"]
    got = pc.run_parallel(canaries, data, rows, timeout, TOOL, 1, measure)
    if not canaries_ok(list(got.values())):
        sys.exit("a canary is WRONG: nothing was measured. Please report " + rows)
    print("canaries as expected; fetching the files ...", flush=True)
    fetch(data, cases)
    got = tf.load_rows([rows])     # (a file that a call before could not download is tried again)
    with open(rows, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in got if r["verdict"] != "not fetched")
    got = pc.run_parallel(todo, data, rows, timeout, TOOL, jobs, measure)
    result = os.path.join(d, name + "-result.jsonl")
    with open(result, "w") as f:
        f.write(json.dumps({"run": "lost-surface", "commit": commit, "count": "trial" if trial else count, "timeout_s": timeout, "jobs": jobs, "cores": cores, "system": "Windows" if os.name == "nt" else "Linux or macOS"}) + "\n")
        f.writelines(json.dumps(got[c["case"]]) + "\n" for c in todo if c["case"] in got)
    ok = summary([result])
    print("\nRESULT FILE (ids, numbers and verdicts only): " + result)
    return ok


def judged(row, arm):
    """None: the winding number of the file does not decide; else is the result right (volume and parts, not the surface)?"""
    a = row[arm]
    if not a["apply"] or a.get("agree") is None or row["decided"] < (0.98 if row["closed"] else 0.8):
        return None
    return a["agree"] >= 0.99 and a["parts_lost"] == 0


def upper(k, n):
    """the one-sided 95 % upper bound of a rate, k of n (exact binomial)"""
    if n == 0 or k == n:
        return 1.0
    lo, hi = k / n, 1.0
    for _ in range(60):
        p = (lo + hi) / 2
        if sum(math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log1p(-p)) for i in range(k + 1)) > 0.05:
            lo = p
        else:
            hi = p
    return hi


def canaries_ok(rows):
    """every canary is there, and every row of them is right (a list that ran in parts has them in each part)"""
    found = [r for r in rows if r["set"] == "canary"]
    return {r["case"] for r in found} == set(CANARIES) and all(r["verdict"] == "done" and canary_ok(r) for r in found)


def canary_ok(r):
    d, g = r["def"], r["grid"]
    if r["case"] == "canary-wall":
        return d["path"] == "PassThrough" and not d["marked"] and g["path"] == "Solidify" and g["marked"] and g["parts_lost"] == 1 and lost(r, "grid")
    if r["case"] == "canary-soup":
        return d["path"] == "Solidify" and not d["marked"] and d["vis_lost"] > 0.01 and not lost(r, "def")
    if r["case"] == "canary-part":
        return not r["closed"] and d["parts"] == 1 and d["parts_lost"] == 1 and d["vis_lost_out"] < GONE and lost(r, "def") and not nothing_gone(r) \
            and [d.get(k) for k in PLANTED] == list(PLANTED.values())
    # (#3413; whether Apply() is true is not asked: a repair that refuses the loss instead is right too)
    return d["marked"] and 0.45 < d["share"] < 0.55 and d["vis_lost_out"] > 0.3


def lost(row, arm):
    """a real loss, by the judge alone: more than 2 % of the visible surface is gone, or a closed part"""
    a = row[arm]
    return (a.get("vis_lost_out") or 0) > LOST or a.get("parts_lost", 0) > 0


def nothing_gone(row):
    """the default repair succeeded and kept the surface, by the judge alone: a mark on it is a false one"""
    a = row["def"]
    return a["apply"] and a.get("vis_lost_out") is not None and a["vis_lost_out"] <= GONE and a.get("parts_lost", 0) == 0


def summary(paths):
    rows = sorted((r for r in tf.load_rows(paths) if "case" in r), key=lambda r: r["n"])
    ok = canaries_ok(rows)
    print("Canaries:", "as expected" if ok else "**WRONG OR MISSING, the run is invalid**")
    # (a shard that failed leaves holes: no verdict from what is left)
    here, of = {r["n"] for r in rows if r["n"] >= 0}, max((r["of"] for r in rows), default=0)
    gaps = sorted(set(range(of)) - here)
    print(f"Files with a row: {len(here)} of {of}" + (f". **INCOMPLETE, no verdict**, missing places in the list: {gaps[:20]}" if gaps else ""))
    ok = ok and not gaps
    done = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done"]
    print("Files without a measurement (timeout, not fetched, failed):", len(here) - len(done), "of", len(here))
    count = lambda k: sum(r["def"].get(k, 0) for r in done)
    print(f"Closed parts judged: {count('parts')}; not judged: {count('parts_thin')} thin-walled shells, {count('parts_flat')} flat or thin and tilted, "
          f"{count('parts_unclear')} unclear beside open surface; {count('parts_hollow')} hollows (no parts). Judged together with another part that they touch: {count('parts_joined')}")
    out = [r for r in done if any(r["def"].get(k, 0) for k in ("parts_thin", "parts_flat", "parts_unclear", "parts_joined"))]
    print(f"Files with a part left out or judged together: {len(out)} of {len(done)}, of these with nothing gone by the judge: {sum(nothing_gone(r) for r in out)}")
    # (the registered bar: false marks of the default repair among the first 60 results with nothing gone in the order of the list, both sets together)
    kept = [r["def"]["marked"] for r in rows if r["set"] != "canary" and r["verdict"] == "done" and nothing_gone(r)][:60]
    print(f"Default repair, first {len(kept)} results with nothing gone: {sum(kept)} marked, at most {upper(sum(kept), len(kept)):.1%} (95 %)")
    first = [r["def"]["marked"] for r in rows if r["set"] != "canary" and r["verdict"] == "done" and judged(r, "def")][:60]
    print(f"Default repair, first {len(first)} results with the right volume: {sum(first)} marked, at most {upper(sum(first), len(first)):.1%} (95 %)")
    # (a right volume can come with surface that is really gone, eg an open sheet: such a mark says something true)
    told = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and r["def"]["marked"]]
    print(f"Default repair, all marked successful results: {len(told)}, with nothing gone: {sum(nothing_gone(r) for r in told)}")
    for r in told:
        if nothing_gone(r):
            print(f"- false mark: {r['case']} ({r['set']}), share {r['def']['share']}, visible and gone {r['def']['vis_lost_out']}")
    few = [r for r in told if not nothing_gone(r) and (r["def"].get("vis_lost_out") or 0) <= GONE]
    print(f"Default repair, marked, and all that is gone is a closed part with at most 1 % of the visible surface: {len(few)} {[r['case'] for r in few]}")
    share = [r["def"]["ms_lost_surface"] / max(1, r["def"]["ms"]) for r in rows if r["set"] != "canary" and r["verdict"] == "done" and "ms_lost_surface" in r["def"]]
    if share:
        print(f"Time of the mark in the repair with it: median {statistics.median(share):.0%}, largest {max(share):.0%}")
    # (the other half of the question: what a caller of the default repair would not be told. All successful results, judged by volume or not)
    gone = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and lost(r, "def")]
    print(f"Default repair, successful results that lost surface or a part: {len(gone)}, not marked: {sum(not r['def']['marked'] for r in gone)}"
          f" ({sum(not r['def']['marked'] and (r['def'].get('vis_lost_out') or 0) <= GONE for r in gone)} of them lost at most 1 % of the visible surface, which the mark does not promise to see)")
    open_ = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and r["def"].get("open_lost", 0) > 0]
    print(f"Default repair, successful results that lost an open part: {len(open_)}, not marked: {sum(not r['def']['marked'] for r in open_)}")
    near = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and not lost(r, "def") and (r["def"].get("vis_lost_out") or 0) > GONE]
    print(f"Between 1 % and 2 % of the visible surface gone: {len(near)}, not marked: {sum(not r['def']['marked'] for r in near)}")
    for r in gone + near:
        if not r["def"]["marked"]:
            print(f"- not marked: {r['case']} ({r['set']}), share {r['def']['share']}, visible and gone {r['def']['vis_lost_out']}, parts lost {r['def']['parts_lost']}, agreement {r['def']['agree']}")
    for which in ("thingi", "web"):
        rs = [r for r in rows if r["set"] == which]
        if not rs:
            continue
        verdicts = {v: sum(r["verdict"] == v for r in rs) for v in sorted({r["verdict"] for r in rs})}
        done = [r for r in rs if r["verdict"] == "done"]
        print(f"\n### {which}: {len(rs)} models, {verdicts}\n")
        print("| Files | Arm | Right results | marked | at most (95 %) | Wrong results | marked | Not judged, successful | marked | Apply() false |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for closed in (True, False):
            part = [r for r in done if r["closed"] == closed]
            for arm in ARMS:
                j = [(judged(r, arm), r[arm]) for r in part]
                right = [a for g, a in j if g is True]
                wrong = [a for g, a in j if g is False]
                open_ = [a for g, a in j if g is None and a["apply"]]
                m = lambda l: sum(a["marked"] for a in l)
                print(f"| {'closed' if closed else 'open'} | {arm} | {len(right)} | {m(right)} | {upper(m(right), len(right)):.1%} | {len(wrong)} | {m(wrong)} | {len(open_)} | {m(open_)} | {sum(not a['apply'] for _, a in j)} |")
        for arm in ARMS:
            for r in done:
                if judged(r, arm) and r[arm]["marked"]:
                    print(f"- marked although right: {r['case']} {arm}, share {r[arm]['share']}, agreement {r[arm]['agree']}, visible lost {r[arm]['vis_lost']}")
        slow = sorted(done, key=lambda r: -r["def"].get("ms_lost_surface", 0))[:3]
        print("- slowest mark (ms):", [(r["case"], r["def"].get("ms_lost_surface", 0), r["def"]["ms"]) for r in slow])
    return ok


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--set", required=True, choices=("thingi", "web", "both")); p.add_argument("--count", type=int, default=5)
    p.add_argument("--first", type=int, default=1201); p.add_argument("--max-tris", type=int, default=200000); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1); p.add_argument("--trial", action="store_true")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=600)
    p.add_argument("--tool", default=TOOL)
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    p = sp.add_parser("local"); p.add_argument("dir"); p.add_argument("--count", type=int, default=60); p.add_argument("--jobs", type=int); p.add_argument("--trial", action="store_true"); p.add_argument("--timeout", type=int, default=600)
    a = ap.parse_args()
    if a.cmd == "plan": plan(a.out, a.set, a.count, a.first, a.max_tris, a.shard, a.shards, a.trial)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    elif not (local(a.dir, a.count, a.timeout, a.jobs, a.trial) if a.cmd == "local" else summary(a.paths)): sys.exit(1)


if __name__ == "__main__":
    main()
