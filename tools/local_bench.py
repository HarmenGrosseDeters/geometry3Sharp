#!/usr/bin/env python3
"""Run a real-data measurement on your own machine (Linux or WSL) with the scripts the workflows use. See tools/LOCAL_BENCH.md.

  python3 tools/local_bench.py <run> --ref <40-hex commit> [--count N] [--jobs J] [--mem-gb G] [--check] ...

One command: checks the machine, checks out the commit, builds, fetches the models into a work folder, runs one model per process
(several at a time, each with a time and a memory limit), and writes one result file. Stop with Ctrl+C; the same command continues.
The result file holds model ids, numbers, the commit, the CPU and the canary result: no meshes, paths, user or machine names.
"""
import argparse, concurrent.futures, fcntl, getpass, hashlib, json, os, platform, re, shutil, signal, socket, subprocess, sys, threading, time, urllib.error, urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIDELITY = "benchmarks/RepairFidelityThingi/thingi_fidelity.py"
HOLLOW = "benchmarks/HollowThingi/hollow_thingi.py"
SPATIAL = "benchmarks/SpatialQueryBruteForce/spatial_queries.py"
LOST = "benchmarks/LostSurfaceRun/lost_surface.py"
CORES_PER_JOB = 4        # a GitHub runner has 4 cores: each model sees the same number
RESERVED_CPUS = 4        # left free so that the machine stays usable
GB = 1024 ** 3


def sh(cmd, cwd=None, log=None):
    """runs a setup step; on a failure shows the end of its output and stops"""
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if log:
        with open(log, "a") as f:
            f.write("$ " + " ".join(cmd) + "\n" + p.stdout + p.stderr)
    if p.returncode != 0:
        sys.exit(f"FAILED: {' '.join(cmd)}\n{(p.stdout + p.stderr)[-2000:]}")
    return p.stdout


def py(src, script, *args):
    return [sys.executable, "-I", os.path.join(src, script), *args]


def read(path):
    if os.path.exists(path):
        with open(path) as f:
            return f.read()
    return None


def json_lines(path):
    """the rows of a rows file (the lines the scripts' own readers take)"""
    rows = []
    if os.path.exists(path):
        with open(path, errors="replace") as f:
            for line in f:
                try:
                    if line.startswith("{"):
                        rows.append(json.loads(line))
                except ValueError:
                    pass   # (a line cut off by Ctrl+C: the script writes the row again)
    return rows


# ---- the runs: how each one is built, planned, run per case and summed up. The steps are those of its workflow. ----

class Fidelity:
    """repair-fidelity-thingi.yml: MeshRobustRepair on self-intersecting Thingi10K models"""
    name, defaults = "repair-fidelity", {"count": 5, "max_tris": 1000000, "timeout": 300}
    canaries = {"196125": "clean"}      # id -> expected verdict
    jobs = None                         # None: as many at a time as the machine allows

    def fetch(self, src, data, cases):
        sh(py(src, FIDELITY, "fetch", data, cases))

    def build(self, a, src, work):
        sh(["dotnet", "build", "benchmarks/RepairFidelityThingi/RepairFidelityThingi.csproj", "-c", "Release"], src, f"{work}/build.log")

    def plan(self, a, src, work, out):
        ids = list(self.canaries)
        sh(py(src, FIDELITY, "plan", out, "--ids", ",".join(ids)))
        if a.ids or a.count:
            sample = out + ".sample"
            sh(py(src, FIDELITY, "plan", sample, "--count", str(a.count), "--max-tris", str(a.max_tris), "--ids", a.ids))
            with open(out, "a") as f:
                f.writelines(l for l in open(sample) if json.loads(l)["id"] not in ids)

    def command(self, a, src, work, case, data, rows):
        return py(src, FIDELITY, "run", case, data, rows, "--timeout", str(a.timeout), "--budget", str(a.budget))

    def limit(self, a):                 # seconds for the whole process of one case (the script has its own limit inside)
        return a.timeout + 120

    def summary(self, a, src, rows):
        return sh(py(src, FIDELITY, "summary", rows))

    def canary(self, a, rows, summary):
        got = {r["id"]: r.get("verdict") for r in rows if r.get("id") in self.canaries}
        bad = {k: got.get(k) for k, v in self.canaries.items() if got.get(k) != v}
        return "ok" if not bad else f"INVALID RUN: expected {self.canaries}, got {bad}"


class Hollow(Fidelity):
    """the hollow-space run of #3248 (benchmarks/HollowThingi on its measurement branch): several library versions per model"""
    name, defaults = "hollow", {"count": 5, "max_tris": 500000, "timeout": 120}
    canaries = {"196125": None, "96453": None}

    def build(self, a, src, work):
        arms = f"{work}/arms"
        if os.path.exists(arms):
            shutil.rmtree(arms)
            sh(["git", "worktree", "prune"], src)
        sh(["sh", "benchmarks/HollowThingi/run_arms.sh", arms, a.arms], src, f"{work}/build.log")
        for d in sorted(os.listdir(arms)):
            if d.startswith("bin-"):
                sh(["dotnet", f"{arms}/{d}/HollowThingi.dll", "plant"], src, f"{work}/build.log")

    def command(self, a, src, work, case, data, rows):
        arms = open(f"{work}/arms/args").read().split()
        return py(src, HOLLOW, "run", case, data, rows, *arms, "--timeout", str(a.timeout))

    def limit(self, a):
        return len(a.arms.split(",")) * (2 * a.timeout + 60) + 120

    def summary(self, a, src, rows):
        return sh(py(src, HOLLOW, "summary", rows))

    def canary(self, a, rows, summary):
        """196125 keeps its 3 hollows on every arm, 96453 has its 2 filled on master (on other arms that is a result); every row
        names the library it ran, which must be the arm's commit"""
        arms = dict(x.split("=", 1) for x in a.arms.split(","))
        bad = []
        for arm, ref in arms.items():
            for k, filled in (("196125", 0), ("96453", 2)):
                if k == "96453" and arm != "master":
                    continue
                r = next((r for r in rows if r.get("id") == k and r.get("arm") == arm), {})
                got = [bool(s["filled"]) for s in r.get("shells", []) if s["cls"] == "hollow"]
                total = 3 if k == "196125" else 2
                if not (r.get("ok") and len(got) == total and sum(got) == filled):
                    bad.append(f"{k} on {arm}")
        sha = {n: r.replace("+resolve", "") for n, r in arms.items()}
        stale = sorted({r["arm"] for r in rows if "lib" in r and not r["lib"].endswith(sha.get(r["arm"], "?"))})
        bad += [f"wrong library in the rows of {n}" for n in stale]
        return "ok" if not bad else "INVALID RUN: " + "; ".join(bad)


class Spatial(Fidelity):
    """spatial queries against brute force, with times (#3369); one model at a time because the times are used"""
    name, defaults = "spatial", {"count": 5, "max_tris": 300000, "timeout": 240}
    canaries, jobs, script = {"canary": None, "canary-plant": None}, 1, SPATIAL

    def build(self, a, src, work):
        sh(["dotnet", "build", "benchmarks/SpatialQueryBruteForce", "-c", "Release"], src, f"{work}/build.log")

    def plan(self, a, src, work, out):
        self.src, self.work = src, work
        sh(py(src, SPATIAL, "plan", out, "--count", str(a.count), "--max-tris", str(a.max_tris)))

    def fetch(self, src, data, cases):
        sh(py(src, self.script, "fetch", data, cases))

    def command(self, a, src, work, case, data, rows):
        return py(src, self.script, "run", case, data, rows, "--timeout", str(a.timeout))

    def judged(self, rows):
        """the script's summary and its exit code (1: a canary is wrong)"""
        path = f"{self.work}/judged.jsonl"
        with open(path, "w") as f:
            f.writelines(json.dumps(r) + "\n" for r in rows)
        return subprocess.run(py(self.src, self.script, "summary", path), capture_output=True, text=True)

    def summary(self, a, src, rows):
        return self.judged(json_lines(rows)).stdout

    def canary(self, a, rows, summary):
        p = self.judged(rows)
        if p.returncode == 0:
            return "ok"
        return "INVALID RUN: " + next((l for l in p.stdout.splitlines() if "canary wrong" in l or l.startswith("Canaries:")), "the summary failed: " + p.stderr[-300:])


class LostSurface(Spatial):
    """the lost-surface mark of MeshRobustRepair (#3248): --count models of each of the two lists; verdicts only, so several at a time"""
    name, defaults = "lost-surface", {"count": 5, "max_tris": 200000, "timeout": 600}
    canaries, jobs, script = {"canary-wall": None, "canary-soup": None, "canary-tube": None, "canary-part": None}, None, LOST

    def build(self, a, src, work):
        sh(["dotnet", "build", "benchmarks/LostSurfaceRun/LostSurfaceRun.csproj", "-c", "Release"], src, f"{work}/build.log")

    def plan(self, a, src, work, out):
        self.src, self.work = src, work
        sh(py(src, LOST, "plan", out, "--set", "both", "--count", str(a.count), "--max-tris", str(a.max_tris)))

    def canary(self, a, rows, summary):
        """only the canaries: the summary's exit code is also 1 while files have no row yet"""
        p = self.judged(rows)
        if "Traceback" in p.stderr:
            return "INVALID RUN: the summary failed: " + p.stderr[-300:]
        return "ok" if "Canaries: as expected" in p.stdout else "INVALID RUN: a canary is wrong or missing"


RUNS = {r.name: r for r in (Fidelity(), Hollow(), Spatial(), LostSurface())}


# ---- the machine ----

def meminfo(key):
    with open("/proc/meminfo") as f:
        for line in f:
            if line.startswith(key + ":"):
                return int(line.split()[1]) * 1024
    return 0


def cpu_name():
    try:
        with open("/proc/cpuinfo") as f:
            return next(l.split(":", 1)[1].strip() for l in f if l.startswith("model name"))
    except (OSError, StopIteration):
        return platform.machine()


def install_hint():
    """the command that installs the .NET 10 SDK here (Ubuntu 22.04 has it only in the backports archive)"""
    cmd = "sudo apt-get update && sudo apt-get install -y dotnet-sdk-10.0"
    release = read("/etc/os-release") or ""
    if re.search(r'^ID=ubuntu$', release, re.M) and re.search(r'^VERSION_ID="22\.04"', release, re.M):
        cmd = "sudo apt-get update && sudo apt-get install -y software-properties-common && sudo add-apt-repository -y ppa:dotnet/backports && " + cmd
    elif not re.search(r'^ID=ubuntu$', release, re.M):
        cmd += "   (other than Ubuntu: docs/internal/qa/local-setup.md)"
    return cmd


def check_machine(work):
    """the list of what is missing; prints what it found"""
    missing = []
    if not os.path.exists("/proc/meminfo"):
        return ["Linux or WSL (run this inside the WSL terminal, not in Windows PowerShell)"]
    if not shutil.which("git"):
        missing.append("git:  sudo apt-get install -y git")
    sdks = subprocess.run(["dotnet", "--list-sdks"], capture_output=True, text=True).stdout if shutil.which("dotnet") else ""
    if not re.search(r"^10\.", sdks, re.M):
        missing.append(".NET 10 SDK:  " + install_hint())
    if sys.version_info < (3, 8):
        missing.append("Python 3.8 or newer")
    free = shutil.disk_usage(work).free
    if free < 10 * GB:
        missing.append(f"disk space: 10 GB free needed, {free / GB:.0f} GB found")
    if meminfo("MemTotal") < 7 * GB:
        missing.append("memory: 8 GB needed; raise 'memory=' in %UserProfile%\\.wslconfig")
    try:
        urllib.request.urlopen("https://huggingface.co/api/datasets/Thingi10K/Thingi10K", timeout=20).close()
    except urllib.error.HTTPError:
        pass   # the server answered (for example "too many requests"); the fetch retries
    except Exception as e:
        missing.append(f"network: huggingface.co not reachable ({type(e).__name__})")
    print(f"machine: {cpu_name()}, {os.cpu_count()} logical CPUs, {meminfo('MemTotal') / GB:.0f} GB memory, {free / GB:.0f} GB free disk")
    if REPO.startswith("/mnt/"):
        print("note: the clone is on a Windows drive; a clone inside WSL (~/geometry3Sharp) builds much faster")
    return missing


def group_rss(pgid):
    """resident memory of all processes of a process group"""
    total, page = 0, os.sysconf("SC_PAGE_SIZE")
    for p in os.listdir("/proc"):
        if p.isdigit():
            try:
                with open(f"/proc/{p}/stat") as f:
                    fields = f.read().rsplit(")", 1)[1].split()
                if int(fields[2]) == pgid:
                    total += int(fields[21]) * page
            except (OSError, IndexError, ValueError):
                pass
    return total


# ---- the cases ----

class Pool:
    """runs one command per case, `jobs` at a time, each in its own process group with a time and a memory limit"""

    def __init__(self, jobs, mem_bytes, seconds, env):
        self.jobs, self.mem, self.seconds, self.env = jobs, mem_bytes, seconds, env
        self.running, self.stop, self.lock = {}, threading.Event(), threading.Lock()

    def one(self, key, cmd, log):
        """"ok", "memory", "time", "failed" or "stopped" """
        if self.stop.is_set():
            return "stopped"
        with open(log, "w") as out:
            p = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, env=self.env, start_new_session=True)
        self.running[key], end, why = [p, 0, None], time.monotonic() + self.seconds, None
        try:
            while p.poll() is None:
                time.sleep(0.2)
                rss = self.running[key][1] = group_rss(p.pid)
                if self.stop.is_set():
                    why = "stopped"
                elif time.monotonic() > end:
                    why = "time"
                elif rss > self.mem:
                    why = "memory"
                else:
                    with self.lock:     # the machine runs short: stop the largest job, it runs again alone
                        if len(self.running) > 1 and meminfo("MemAvailable") < GB and key == max(self.running, key=lambda k: self.running[k][1]):
                            why = "memory"
                            self.running.pop(key)
                if why:
                    break
        finally:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()
            self.running.pop(key, None)
        return why or ("ok" if p.returncode == 0 else "failed")

    def map(self, keys, make, done):
        ex = concurrent.futures.ThreadPoolExecutor(self.jobs)
        try:
            futures = {ex.submit(self.one, k, *make(k)): k for k in keys}
            for f in concurrent.futures.as_completed(futures):
                done(futures[f], f.result())
        except BaseException:      # Ctrl+C: stop the running processes
            self.stop.set()
            raise
        finally:
            ex.shutdown(wait=True)


def timed_out(row, timeout):
    """the process hit its limit, or (hollow) the repair ran out of its own time, which its row shows only as a refusal"""
    return row.get("verdict") == "timeout" or row.get("error") == "timeout" or row.get("repair_s", 0) >= timeout


def broke(row):
    return row.get("verdict") == "process failed" or str(row.get("error", "")).startswith("process failed")


def write_rows(path, rows):
    with open(path, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in rows)


def arms_of(a):
    return dict(x.split("=", 1) for x in a.arms.split(",")) if getattr(a, "arms", "") else {}


def run_cases(pool, run, a, src, work, cases, data, progress=print):
    """every case once in parallel; then the cases that hit the time or memory limit again, one at a time (so that the load of the
    others does not decide a verdict). Rows with an answer are never computed again. Returns {case: why} of the cases that gave no
    full answer. Markers in <work>/cases resume it."""
    d = f"{work}/cases"
    os.makedirs(d, exist_ok=True)

    def status(k):
        return read(f"{d}/{k}.done")

    def make(k):
        with open(f"{d}/{k}.case", "w") as f:
            f.write(json.dumps(cases[k]) + "\n")
        return run.command(a, src, work, f"{d}/{k}.case", data, f"{d}/{k}.rows"), f"{d}/{k}.log"

    start, count = time.time(), [0]

    def phase(keys, jobs, alone):
        def done(k, why):
            if why == "stopped":
                return
            with open(f"{d}/{k}.done", "w") as f:
                f.write(why)
            if alone:       # which rows had their second try
                with open(f"{d}/{k}.alone", "a") as f:
                    f.write("".join(r.get("arm", "-") + "\n" for r in json_lines(f"{d}/{k}.rows")) + ("" if why == "ok" else f"{why}:{a_arms}\n"))
            count[0] += 1
            eta = (time.time() - start) / count[0] * (len(keys) - count[0])
            walls = sum(r.get("wall_s", 0) for r in json_lines(f"{d}/{k}.rows"))
            progress(f"[{count[0]}/{len(keys)}] {k}: {why}, {walls:.0f} s; about {eta / 60:.0f} min left" + (" (alone)" if alone else ""), flush=True)
        pool.jobs, count[0] = jobs, 0
        pool.map(keys, make, done)

    def retry(k):
        tried = (read(f"{d}/{k}.alone") or "").split("\n")
        if status(k) in ("memory", "time") and f"{status(k)}:{a_arms}" not in tried:
            return True
        return any(late(r) and r.get("arm", "-") not in tried for r in json_lines(f"{d}/{k}.rows"))

    def late(r):
        return (not arms or r.get("arm") in arms) and timed_out(r, timeout)

    a_arms, arms, timeout = getattr(a, "arms", ""), arms_of(a), getattr(a, "timeout", float("inf"))
    for k in cases:       # a new start tries again what gave no answer (the limits may be higher now)
        rows = json_lines(f"{d}/{k}.rows")
        if status(k) not in (None, "ok") or any(broke(r) for r in rows):
            if any(broke(r) for r in rows):
                write_rows(f"{d}/{k}.rows", [r for r in rows if not broke(r)])
            for ext in ("done", "alone"):
                if os.path.exists(f"{d}/{k}.{ext}"):
                    os.remove(f"{d}/{k}.{ext}")
    jobs = pool.jobs
    phase([k for k in cases if status(k) is None], jobs, False)
    again = [k for k in cases if retry(k)]
    if again and jobs > 1:
        for k in again:
            if os.path.exists(f"{d}/{k}.rows"):
                write_rows(f"{d}/{k}.rows", [r for r in json_lines(f"{d}/{k}.rows") if not late(r)])
            os.remove(f"{d}/{k}.done")
        progress(f"{len(again)} cases hit a limit under load: running them again, one at a time", flush=True)
        start = time.time()
        phase(again, 1, True)
    pool.jobs = jobs
    return {k: status(k) for k in cases if status(k) != "ok"}


def new_arms(work, before, now):
    """other library versions: every case runs again (the script computes only the missing rows); the rows of a version whose
    commit changed under the same name are dropped. Returns all versions that have rows here."""
    old, new = (dict(x.split("=", 1) for x in s.split(",")) for s in (before, now))
    changed = {n for n in new if n in old and old[n] != new[n]}
    d = f"{work}/cases"
    for n in os.listdir(d) if os.path.isdir(d) else []:
        if n.endswith(".done") or (n.endswith(".alone") and changed):
            os.remove(f"{d}/{n}")
        elif n.endswith(".rows") and changed:
            print(f"dropping the rows of {', '.join(sorted(changed))} in {n[:-5]}: its commit changed")
            write_rows(f"{d}/{n}", [r for r in json_lines(f"{d}/{n}") if r.get("arm") not in changed])
    return ",".join(f"{n}={r}" for n, r in {**old, **new}.items())


def scrub(value):
    """no local paths, user or machine names in what leaves the machine (strings only: the field names stay)"""
    if isinstance(value, dict):
        return {k: scrub(v) for k, v in value.items()}
    if isinstance(value, list):
        return [scrub(v) for v in value]
    if not isinstance(value, str):
        return value
    text = re.sub(r"(?<![\w.<])/(?:home|root|mnt|media|tmp|Users|var)/[^\"':\n]*", "<path>", value)
    for word, with_ in ((getpass.getuser(), "<user>"), (socket.gethostname(), "<host>")):
        if len(word) >= 3 and word not in ("root", "user"):
            text = re.sub(rf"(?<![A-Za-z0-9]){re.escape(word)}(?![A-Za-z0-9])", with_, text, flags=re.I)
    return text


def write_result(path, header, rows, summary):
    """line 1 'run| {...}', then the rows as the runner writes them, then the summary as comment: the scripts' `summary` reads this file"""
    lines = ["run| " + json.dumps(scrub(header))] + [json.dumps(scrub(r)) for r in rows] + ["# " + scrub(l) for l in summary.splitlines()]
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def check_canary(run, a, work, cases):
    """the canary cases run first: a wrong one stops the run before anything else is computed"""
    rows = [r for k in cases for r in json_lines(f"{work}/cases/{k}.rows")]
    canary = run.canary(a, rows, "")
    if canary != "ok":
        report = f"{work}/canary-failed.txt"
        with open(report, "w") as f:
            f.write(scrub(canary + "\n" + "".join(f"--- {k}\n{read(f'{work}/cases/{k}.log') or ''}" for k in cases)))
        for k in cases:       # so that the next call computes them again
            for ext in ("rows", "done", "alone"):
                if os.path.exists(f"{work}/cases/{k}.{ext}"):
                    os.remove(f"{work}/cases/{k}.{ext}")
        sys.exit(f"STOPPED, canary wrong: {canary}\nThe other models were not run. Please upload this file: {report}")
    print("canary: ok, running the models", flush=True)


def stop_on_signals():
    """a closed terminal or kill stops the models like Ctrl+C (they run in their own process groups)"""
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", choices=sorted(RUNS))
    ap.add_argument("--ref", required=True, help="the commit to measure (all 40 characters)")
    ap.add_argument("--arms", default="", help="hollow: name=commit, comma separated, one named master")
    ap.add_argument("--count", type=int, help="models besides the canaries (default 5)")
    ap.add_argument("--ids", default="", help="only these models (comma list)")
    ap.add_argument("--max-tris", type=int)
    ap.add_argument("--timeout", type=int, help="seconds per repair")
    ap.add_argument("--budget", type=int, default=60, help="repair-fidelity: seconds per sampled measure")
    ap.add_argument("--jobs", type=int, help="models at a time (default: from the CPUs and the free memory)")
    ap.add_argument("--mem-gb", type=float, help="memory limit per model (default: 12, at most 3/4 of the memory)")
    ap.add_argument("--work", default=os.path.expanduser("~/g3bench"), help="work folder outside the repository")
    ap.add_argument("--check", action="store_true", help="only check the machine")
    a = ap.parse_args(argv)
    run = RUNS[a.run]
    for k, v in run.defaults.items():
        if getattr(a, k) is None:
            setattr(a, k, v)
    if not re.fullmatch(r"[0-9a-f]{40}", a.ref):
        ap.error("--ref must be a full 40-character commit")
    if a.run in ("spatial", "lost-surface") and a.ids:
        ap.error(f"the {a.run} run has no --ids")
    if a.run == "hollow":
        a.arms = a.arms or f"master={a.ref}"
        if not all(re.fullmatch(r"[A-Za-z0-9_-]+=[0-9a-f]{40}(\+resolve)?", x) for x in a.arms.split(",")) or not re.search(r"(^|,)master=", a.arms):
            ap.error("--arms is name=<40-character commit>[+resolve], comma separated, one of them named master")

    work_root = os.path.realpath(a.work)
    if os.path.commonpath([work_root, os.path.realpath(REPO)]) == os.path.realpath(REPO):
        ap.error("--work must be outside the repository (models are never committed)")
    stop_on_signals()
    os.environ.update(DOTNET_CLI_TELEMETRY_OPTOUT="1", DOTNET_NOLOGO="1")
    os.makedirs(a.work, exist_ok=True)
    missing = check_machine(a.work)
    if missing:
        sys.exit("missing:\n  " + "\n  ".join(missing))
    jobs = a.jobs or run.jobs or max(1, min(((os.cpu_count() or 4) - RESERVED_CPUS) // CORES_PER_JOB, int(meminfo("MemAvailable") / (3 * GB))))
    mem = a.mem_gb or min(12.0, 0.75 * meminfo("MemTotal") / GB)
    print(f"{jobs} models at a time, {CORES_PER_JOB} threads each, at most {mem:.0f} GB per model (most need under 1 GB)")
    if run.jobs == 1 and jobs > 1:
        print("warning: this run's times are used; --jobs above 1 distorts them")
    if a.check:
        return 0

    key = json.dumps([a.run, a.ref, a.count, a.ids, a.max_tris, a.timeout, a.budget])
    work = os.path.join(os.path.abspath(a.work), f"{a.run}-{a.ref[:8]}-{hashlib.sha1(key.encode()).hexdigest()[:6]}")
    src, data = f"{work}/src", f"{work}/data"
    os.makedirs(work, exist_ok=True)
    lock = open(f"{work}/lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit("this run is already going in another terminal")
    if not os.path.exists(f"{work}/checked-out"):
        shutil.rmtree(src, ignore_errors=True)     # a checkout cut off by Ctrl+C
        sh(["git", "fetch", "-q", "origin", a.ref], REPO)
        sh(["git", "worktree", "prune"], REPO)
        sh(["git", "worktree", "add", "-q", "--detach", src, a.ref], REPO)
        open(f"{work}/checked-out", "w").close()
    before = read(f"{work}/arms.given")
    given = a.arms
    if a.arms and before and before != a.arms:
        given = new_arms(work, before, a.arms)
        if os.path.exists(f"{work}/built"):
            os.remove(f"{work}/built")
    if not os.path.exists(f"{work}/built"):
        print("building (a few minutes the first time) ...", flush=True)
        run.build(a, src, work)
        open(f"{work}/built", "w").close()
        with open(f"{work}/arms.given", "w") as f:
            f.write(given)
    run.plan(a, src, work, f"{work}/cases.jsonl")
    cases = {c["case"]: c for c in (json.loads(l) for l in open(f"{work}/cases.jsonl") if l.strip())}
    print(f"{len(cases)} models; fetching ...", flush=True)
    run.fetch(src, data, f"{work}/cases.jsonl")

    env = dict(os.environ, DOTNET_PROCESSOR_COUNT=str(CORES_PER_JOB))
    pool = Pool(jobs, mem * GB, run.limit(a), env)
    os.nice(10)
    first = {k: c for k, c in cases.items() if c["id"] in run.canaries}
    run_cases(pool, run, a, src, work, first, data)
    check_canary(run, a, work, first)
    no_answer = run_cases(pool, run, a, src, work, cases, data)

    all_rows = [r for k in cases for r in json_lines(f"{work}/cases/{k}.rows") if not a.arms or r.get("arm") in arms_of(a)]
    write_rows(f"{work}/rows.jsonl", all_rows)
    summary = run.summary(a, src, f"{work}/rows.jsonl")
    canary = run.canary(a, all_rows, summary)
    header = {"run": a.run, "ref": a.ref, "arms": open(f"{work}/arms/refs.txt").read().split("\n")[:-1] if a.run == "hollow" else [],
              "args": {"count": a.count, "ids": a.ids, "max_tris": a.max_tris, "timeout_s": a.timeout, "budget_s": a.budget},
              "cpu": cpu_name(), "logical_cpus": os.cpu_count(), "memory_gb": round(meminfo("MemTotal") / GB),
              "dotnet": sh(["dotnet", "--version"]).strip(), "jobs": jobs, "threads_per_job": CORES_PER_JOB, "mem_limit_gb": round(mem),
              "cases": len(cases), "no_answer": no_answer, "canary": canary,
              "over_timeout": sorted(f"{r.get('id')} {r.get('arm', '')}".strip() for r in all_rows if timed_out(r, a.timeout)),
              "tool": sh(["git", "rev-parse", "HEAD"], REPO).strip(),
              "times": "not comparable with the runners (mixed cores" + (", parallel jobs)" if jobs > 1 else ")")}
    result = os.path.join(os.path.abspath(a.work), f"result-{os.path.basename(work)}.txt")
    write_result(result, header, all_rows, summary)
    shutil.rmtree(data, ignore_errors=True)
    print(f"\ncanary: {canary}\nmodels without an answer: {len(no_answer)}\nupload this file: {result}")
    return 0 if canary == "ok" else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("\nstopped. The same command continues where it stopped.")
