#!/usr/bin/env python3
"""Web pairs on your own machine (Windows PowerShell or Linux): the measurement of benchmarks/EndToEndBoolean, repair then exact boolean,
on random Objaverse pairs, judged by libigl. Run it from a checkout of the commit to measure:

  python -I tools/local_pairs.py --work <folder outside the repository> [--pairs 200] [--jobs 4] [--push]

It makes its own Python environment in the work folder, builds, runs the canary, fetches the models, runs one pair per process and
writes result/ (rows.jsonl, summary.txt, commit.txt: ids, counts, verdicts and times; no meshes, paths or names). The same command
continues after an interruption. Temporary files and package caches go into the work folder, so it can be on any drive. --push commits result/ under a neutral identity to a new branch runs/web-pairs-<commit>.
"""
import argparse, concurrent.futures, getpass, json, os, platform, re, shutil, socket, subprocess, sys, time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
E2E = os.path.join(REPO, "benchmarks", "EndToEndBoolean", "end_to_end.py")
PACKAGES = ["numpy==2.5.3", "manifold3d==4.0.0", "libigl==2.6.3", "trimesh==5.2.6", "scipy==1.18.1"]   # (as end-to-end-boolean.yml)
HEAP_PARALLEL, HEAP_ALONE = "0x100000000", "0x300000000"      # managed memory per pair: 4 GB side by side, 12 GB alone
OPS = ("Union", "Intersection", "Difference")


def scrub(value):
    """no local paths, user or machine names in what leaves the machine"""
    if isinstance(value, dict):
        return {k: scrub(v) for k, v in value.items()}
    if isinstance(value, list):
        return [scrub(v) for v in value]
    if not isinstance(value, str):
        return value
    text = re.sub(r"(?<![A-Za-z0-9])[A-Za-z]:[\\/][^\"'\n]*", "<path>", value)
    text = re.sub(r"(?<![\w.<])/(?:home|root|mnt|media|tmp|Users|var)/[^\"':\n]*", "<path>", text)
    words = [(getpass.getuser(), "<user>"), (socket.gethostname(), "<host>")]
    for word, with_ in words:
        if len(word) >= 3 and word.lower() not in ("root", "user"):
            text = re.sub(rf"(?<![A-Za-z0-9]){re.escape(word)}(?![A-Za-z0-9])", with_, text, flags=re.I)
    return text


def for_upload(value):
    """a row as it leaves the machine: of the output of a crashed process only the names of the exceptions, because end_to_end.py cuts that text to its
    last characters and so can cut a path in the middle, where scrub does not see it"""
    if isinstance(value, dict):
        crash = value.get("status") == "crash"
        return {k: names_only(v) if k == "error" or (k == "why" and crash) or (k == "prepare" and isinstance(v, str)) else for_upload(v) for k, v in value.items()}
    return [for_upload(v) for v in value] if isinstance(value, list) else scrub(value)


def names_only(text):
    found = re.findall(r"\b[A-Z][A-Za-z]*(?:Exception|Error|Expired)\b", str(text))
    return " ".join(["crash"] * str(text).startswith("crash") + list(dict.fromkeys(found))) or "crash"


def rows_in(path):
    """the complete rows of a rows file (a line cut off by an interruption is left out)"""
    rows = []
    if os.path.exists(path):
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    pass
    return rows


def write_lines(path, lines):
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.writelines(l + "\n" for l in lines)


def failed(row):
    """a row without a full answer: an error, a timeout, a crash, memory that ran out or a result that was not checked, which load or the memory limit can cause.
    (EndToEndBoolean catches an OutOfMemoryException and reports the operation as refused)"""
    if "error" in row or str(row.get("prepare", "")).startswith("crash") or "OutOfMemory" in json.dumps(row):
        return True
    return any(isinstance(r, dict) and (r.get("status") in ("timeout", "crash") or (r.get("status") == "ok" and "defects" not in r))
               for p in row.get("paths", {}).values() for r in p.values())


def sh(cmd, **kw):
    p = subprocess.run(cmd, capture_output=True, text=True, errors="replace", **kw)
    if p.returncode != 0:
        sys.exit(f"FAILED: {' '.join(cmd)}\n{(p.stdout + p.stderr)[-3000:]}")
    return p.stdout


def keep_in(work):
    """temporary files and the caches of pip, NuGet and dotnet go into the work folder, not to the system drive"""
    dirs = {"TEMP": "tmp", "TMP": "tmp", "TMPDIR": "tmp", "PIP_CACHE_DIR": "cache/pip", "NUGET_PACKAGES": "cache/nuget",
            "NUGET_HTTP_CACHE_PATH": "cache/nuget-http", "NUGET_PLUGINS_CACHE_PATH": "cache/nuget-plugins", "DOTNET_CLI_HOME": "cache/dotnet"}
    env = {k: os.path.join(work, *v.split("/")) for k, v in dirs.items()}
    for d in env.values():
        os.makedirs(d, exist_ok=True)
    # (a build server left from another build would keep its own temporary folder)
    env.update(MSBUILDDISABLENODEREUSE="1", UseSharedCompilation="false")
    return env


def venv_python(work):
    """the interpreter of the environment in the work folder, made and filled the first time"""
    d = os.path.join(work, "venv")
    exe = os.path.join(d, "Scripts", "python.exe") if os.name == "nt" else os.path.join(d, "bin", "python")
    mark = os.path.join(d, "filled")
    if not os.path.exists(mark):
        print("installing the Python packages ...", flush=True)
        sh([sys.executable, "-m", "venv", d])
        sh([exe, "-m", "pip", "install", "-q", *PACKAGES])
        open(mark, "w").close()
    return exe


def run_pair(python, work, i, timeout, heap):
    env = dict(os.environ, E2E_PATHS="repair,pipeline", E2E_POSES="random", DOTNET_PROCESSOR_COUNT="4", OMP_NUM_THREADS="4",
               DOTNET_GCHeapHardLimit=heap, PYTHONUTF8="1")
    case, rows = (os.path.join(work, "cases", f"{i}.{x}") for x in ("case", "rows"))
    write_lines(rows, [json.dumps(r) for r in rows_in(rows)])      # end_to_end.py skips the rows that are there
    low = {"creationflags": 0x4000} if os.name == "nt" else {}     # below normal priority
    subprocess.run([python, E2E, "run", os.path.join(work, "data"), case, rows, "--timeout", str(timeout)], env=env,
                   capture_output=True, text=True, errors="replace", timeout=6 * timeout + 600, **low)


def phase(python, work, ids, jobs, timeout, heap, what):
    start = time.time()
    ex = concurrent.futures.ThreadPoolExecutor(jobs)
    try:
        futures = {ex.submit(run_pair, python, work, i, timeout, heap): i for i in ids}
        for n, f in enumerate(concurrent.futures.as_completed(futures), 1):
            i = futures[f]
            try:
                f.result()
            except subprocess.TimeoutExpired:
                print(f"pair {i}: over the time limit of the whole process")
            left = (time.time() - start) / n * (len(ids) - n) / 60
            bad = any(map(failed, rows_in(os.path.join(work, "cases", f"{i}.rows"))))
            print(f"{what} [{n}/{len(ids)}] pair {i}{' (no full answer)' if bad else ''}; about {left:.0f} min left", flush=True)
    finally:
        ex.shutdown(wait=True, cancel_futures=True)


def silent_count(rows, verdicts, path):
    """(operations with a bad result reported as good, judged operations) of one path"""
    v = [x for r in rows for x in verdicts(r, path) if x != "not judged"]
    return sum(x.startswith("silent") for x in v), len(v)


def marked(row):
    """the repair of one of the two files says that surface of a solid is gone (MeshRobustRepair.Losses.OuterSurface): not silent for a caller who reads it"""
    r = row.get("paths", {}).get("repair", {})
    return any("OuterSurface" in str(r.get(k, "")) for k in ("losses_A", "losses_B"))


def push(work, result, sha):
    """result/ as the only content of a new branch, committed under a neutral identity"""
    d = os.path.join(work, "upload")
    if os.path.exists(d):
        shutil.rmtree(d, onerror=lambda f, p, e: (os.chmod(p, 0o700), f(p)))    # (git objects are read-only on Windows)
    shutil.copytree(result, os.path.join(d, "web-pairs"))
    url = sh(["git", "-C", REPO, "remote", "get-url", "origin"]).strip()
    git = ["git", "-C", d, "-c", "commit.gpgsign=false"]
    sh(git + ["init", "-q"])
    sh(git + ["add", "web-pairs"])
    who = {f"GIT_{r}_{k}": v for r in ("AUTHOR", "COMMITTER") for k, v in (("NAME", "geometry3Sharp CI"), ("EMAIL", "ci@example.invalid"))}      # (before any setting of git)
    sh(git + ["commit", "-q", "-m", f"web pairs: local result for {sha[:8]}"], env=dict(os.environ, **who))
    branch = f"runs/web-pairs-{sha[:8]}-{int(time.time())}"
    sh(git + ["push", "-q", url, f"HEAD:refs/heads/{branch}"])
    print("pushed to branch", branch)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work", required=True, help="work folder outside the repository (keep it short on Windows)")
    ap.add_argument("--pairs", type=int, default=200)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--timeout", type=int, default=120, help="seconds per path and pair, as on the runners")
    ap.add_argument("--push", action="store_true")
    a = ap.parse_args(argv)
    work = os.path.realpath(a.work)
    if os.path.commonprefix([work + os.sep, os.path.realpath(REPO) + os.sep]) == os.path.realpath(REPO) + os.sep:
        sys.exit("--work must be outside the repository (models are never committed)")
    if sys.version_info < (3, 12):
        sys.exit("Python 3.12 or newer is needed (the pinned numpy has no older build)")
    if not re.search(r"^10\.", sh(["dotnet", "--list-sdks"]), re.M):
        sys.exit("the .NET 10 SDK is needed")
    os.environ.update(keep_in(work), DOTNET_CLI_TELEMETRY_OPTOUT="1", DOTNET_NOLOGO="1")
    sha = sh(["git", "-C", REPO, "rev-parse", "HEAD"]).strip()
    if sh(["git", "-C", REPO, "status", "--porcelain", "--untracked-files=no"]).strip():
        sys.exit("the checkout has local changes, so the result would not belong to its commit")
    for d in ("cases", "data/meshes", "result"):
        os.makedirs(os.path.join(work, d), exist_ok=True)
    mark = os.path.join(work, "commit")
    if os.path.exists(mark) and open(mark).read() != f"{sha} {a.pairs}":
        sys.exit("the work folder holds a run of another commit or size: use another --work")
    with open(mark, "w") as f:
        f.write(f"{sha} {a.pairs}")

    python = venv_python(work)
    print("building (a few minutes the first time) ...", flush=True)
    sh(["dotnet", "build", os.path.join(REPO, "benchmarks", "EndToEndBoolean", "EndToEndBoolean.csproj"), "-c", "Release"])
    print("canary ...", flush=True)
    canary = subprocess.run([python, E2E, "canary"], capture_output=True, text=True, errors="replace", env=dict(os.environ, PYTHONUTF8="1"))
    if canary.returncode != 0:
        write_lines(os.path.join(work, "result", "canary-failed.txt"), [scrub((canary.stdout + canary.stderr)[-20000:])])
        sys.exit("STOPPED, canary wrong. Send result/canary-failed.txt from the work folder.")
    print("canary: ok")
    if os.path.exists(os.path.join(work, "result", "canary-failed.txt")):
        os.remove(os.path.join(work, "result", "canary-failed.txt"))      # (of an earlier start; it would be pushed with the result)

    data, cases_file = os.path.join(work, "data"), os.path.join(work, "cases.jsonl")
    if not os.path.exists(cases_file):
        sh([python, E2E, "plan", data, cases_file + ".tmp", "--pairs", str(a.pairs), "--source", "objaverse-all", "--max-tris", "50000"])
        os.replace(cases_file + ".tmp", cases_file)
    cases = {c["pair"]: c for c in rows_in(cases_file)}
    print(f"fetching the models of {len(cases)} pairs ...", flush=True)
    lost = set()      # (not measured: a failed download says nothing about the library; the same command tries it again)
    for n, (i, c) in enumerate(sorted(cases.items()), 1):
        path = os.path.join(work, "cases", f"{i}.case")
        write_lines(path, [json.dumps(c)])
        if not rows_in(os.path.join(work, "cases", f"{i}.rows")):
            p = subprocess.run([python, E2E, "fetch", data, path], capture_output=True, text=True, errors="replace")
            if p.returncode != 0:
                lost.add(i)
                print(f"pair {i}: a model could not be fetched")
        if n % 20 == 0:
            print(f"  {n}/{len(cases)}", flush=True)

    done = lambda i: bool(rows_in(os.path.join(work, "cases", f"{i}.rows")))
    todo = [i for i in sorted(cases) if not done(i) and i not in lost]
    pilot, rest = todo[:5], todo[5:]
    phase(python, work, pilot, a.jobs, a.timeout, HEAP_PARALLEL, "pilot")
    broken = [r for i in pilot for r in rows_in(os.path.join(work, "cases", f"{i}.rows")) if "error" in r or "paths" not in r]
    if pilot and len(broken) == len(pilot):
        sys.exit("STOPPED: none of the first pairs gave a result: " + scrub(json.dumps(broken[0]))[:2000])
    phase(python, work, rest, a.jobs, a.timeout, HEAP_PARALLEL, "run")

    alone = os.path.join(work, "alone.txt")      # the pairs that had their second try
    tried = set(open(alone).read().split()) if os.path.exists(alone) else set()
    again = [i for i in sorted(cases) if i not in lost and str(i) not in tried and (not done(i) or any(map(failed, rows_in(os.path.join(work, "cases", f"{i}.rows")))))]
    if again:
        print(f"{len(again)} pairs without a full answer run again, one at a time")
        for i in again:
            write_lines(os.path.join(work, "cases", f"{i}.rows"), [])
        phase(python, work, again, 1, a.timeout, HEAP_ALONE, "again")
        with open(alone, "a") as f:
            f.write("".join(f"{i}\n" for i in again))

    rows = [r for i in sorted(cases) for r in rows_in(os.path.join(work, "cases", f"{i}.rows"))]
    result = os.path.join(work, "result")
    rows_file = os.path.join(result, "rows.jsonl")
    write_lines(rows_file, [json.dumps(for_upload(r)) for r in rows])
    summary = sh([python, E2E, "summary", rows_file], env=dict(os.environ, PYTHONUTF8="1"))
    sys.path.insert(0, os.path.dirname(E2E))
    import end_to_end as e      # (its top-level imports are the standard library)
    head = []
    for path in ("repair", e.BOTH):
        s, n = silent_count(rows, e.verdicts, path)
        head.append(f"{path}: {s} of {n} judged operations are silently wrong")
    m, _ = silent_count([r for r in rows if marked(r)], e.verdicts, "repair")
    head.append(f"repair: of the silently wrong ones, {m} are on a pair where the repair marked lost surface")
    write_lines(os.path.join(result, "summary.txt"), [scrub(l) for l in head + [""] + summary.splitlines()])
    missing = [i for i in sorted(cases) if not done(i)]
    write_lines(os.path.join(result, "commit.txt"), [f"library and scripts {sha}", f"web pairs (objaverse-all) 0 to {a.pairs - 1}, pose random",
                f"pairs without a row (not measured): {missing}", "canary: ok", f"logical CPUs {os.cpu_count()}, {a.jobs} pairs at a time, {platform.system()}",
                "a pair without a full answer had a second try alone, which a runner does not give", "times are not comparable with the runners"])
    shutil.rmtree(data, ignore_errors=True)
    print("\n" + "\n".join(head))
    print("result folder: result/ in the work folder")
    if a.push:
        push(work, result, sha)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nstopped. The same command continues where it stopped.")
