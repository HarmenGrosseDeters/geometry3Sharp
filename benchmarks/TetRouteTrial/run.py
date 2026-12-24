#!/usr/bin/env python3
"""RUN BRANCH ONLY (#2964): the default mesher ("off") and with FinalDihedralDegrees = 15 ("final") on the ids of ids.txt. Windows, Linux or WSL; Python 3 and the .NET 10 SDK.

  python benchmarks/TetRouteTrial/run.py --out <folder outside the repository> [--count N] [--jobs J] [--ids a,b]

Builds, runs the canary, then J models at a time (4 threads and 3 GB each). What ends without an answer (time, memory, crash) runs once more alone, with 10 GB. The same
command continues after a stop. rows.csv holds model ids and numbers only; the models are deleted after use.
"""
import argparse, concurrent.futures as cf, math, os, platform, subprocess, sys, threading, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__)); URL = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/%s.stl"
DLL = {n: os.path.join(HERE, n, "bin", "Release", "net10.0", n + ".dll") for n in ("route", "judge")}
lock = threading.Lock()


def run(cmd, limit, gb, cwd):
    """the last line of the output; NO_ROW:<why> without one"""
    env = dict(os.environ, DOTNET_PROCESSOR_COUNT="4", DOTNET_GCHeapHardLimit="%x" % (gb << 30), DOTNET_CLI_TELEMETRY_OPTOUT="1")
    try:
        p = subprocess.run(["dotnet"] + cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=limit, env=env, cwd=cwd, text=True)
    except subprocess.TimeoutExpired:
        return "NO_ROW:time"
    lines = p.stdout.strip().splitlines()
    return lines[-1][:600] if p.returncode == 0 and lines else "NO_ROW:exit %d" % p.returncode


def numbers(row):
    f = row.split(","); return dict(zip(f[1::2], f[2::2]))


def number(d, k):
    try: return float(d.get(k, "nan"))
    except ValueError: return math.nan


def one(arm, source, name, work, limit, gb):
    o = os.path.join(work, "%s.%s.tet" % (name, arm)); t0 = time.time()
    s = run([DLL["route"], source, name, o, arm], limit, gb, work); sec = time.time() - t0; row = "NONE"
    if os.path.exists(o):
        row = run([DLL["judge"], "judge", source, o, name], 600, 10, work); os.remove(o)
    return "%s;%s;%.1f;%s;%s" % (arm, name, sec, s, row)


def fetch(i, work):
    f = os.path.join(work, i + ".stl")
    for k in range(6):
        try:
            with urllib.request.urlopen(URL % i, timeout=120) as r, open(f, "wb") as w:
                while True:
                    b = r.read(1 << 20)
                    if not b: return f
                    w.write(b)
        except OSError: time.sleep(10 * (k + 1))
    return None


def main():
    a = argparse.ArgumentParser(); a.add_argument("--out", required=True); a.add_argument("--count", type=int, default=100); a.add_argument("--jobs", type=int, default=4); a.add_argument("--ids", default="")
    a = a.parse_args(); work = os.path.abspath(a.out); os.makedirs(work, exist_ok=True); rows = os.path.join(work, "rows.csv")
    for n in DLL:
        if os.path.exists(DLL[n]): os.remove(DLL[n])          # (a failed build must not leave the old program in place)
        p = subprocess.run(["dotnet", "build", os.path.join(HERE, n), "-c", "Release", "-v", "q", "-nologo"], stdout=subprocess.PIPE, text=True)
        if p.returncode or not os.path.exists(DLL[n]): sys.exit("BUILD FAILED\n" + p.stdout[-1500:])
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=HERE, stdout=subprocess.PIPE, text=True).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=HERE, stdout=subprocess.PIPE, text=True).stdout.strip()
    if dirty: sys.exit("the checkout has changes")

    def say(line):
        with lock:
            with open(rows, "a", encoding="ascii", errors="replace") as f: f.write(line + "\n")
            print(line[:230], flush=True)
    say("# commit %s, %s, .NET %s, %d jobs" % (commit, platform.system(), subprocess.run(["dotnet", "--version"], stdout=subprocess.PIPE, text=True).stdout.strip(), a.jobs))
    good = True
    for arm, src, want in (("off", "slab", True), ("off", "thinslab", False), ("final", "slab", True)):
        r = one(arm, src, src, work, 900, 10); say("# canary " + r); d = numbers(r.split(";")[4])
        ok = d.get("valid", "").strip() == "yes" and number(d, "exact") <= 0.05 and number(d, "mindih") >= (14.99 if arm == "final" else 9.99)
        good = good and (ok if want else ",InputNotFollowed," in r)
    f = fetch("257591", work)
    for arm in ("off", "final"):
        r = one(arm, f, "257591", work, 900, 10) if f else "no mesh;;;;"; say("# canary " + r)
        good = good and (",hash,94ff169d0dcce254," in r if arm == "off" else number(numbers(r.split(";")[4]), "mindih") >= 14.99)
    if f: os.remove(f)
    if not good: say("# INVALID RUN: a canary is wrong"); sys.exit(1)
    say("# canaries as expected")

    done = {}
    for l in open(rows, encoding="ascii"):
        f = l.rstrip("\n").split(";")
        if len(f) >= 5 and not l.startswith("#"): done.setdefault((f[1], f[0]), []).append(f)
    answered = lambda i, w: any(not r[3].startswith("NO_ROW") and not r[4].startswith("NO_ROW") for r in done.get((i, w), []))
    ids = [x for x in a.ids.split(",") if x] or open(os.path.join(HERE, "ids.txt")).read().split()[:a.count]
    again = []

    def model(i, gb, limit, last):
        todo = [w for w in ("off", "final") if not answered(i, w) and not any(r[-1] == "alone" for r in done.get((i, w), []))]
        if not todo: return
        f = fetch(i, work)
        if f is None: say("# %s MISSING_MESH" % i); return
        try:
            for w in todo:
                r = one(w, f, i, work, limit, gb)
                if "NO_ROW" in r and not last:
                    with lock: again.append(i)
                    say("# first try " + r)
                else: say(r + (";alone" if last else ""))
        finally: os.remove(f)
    with cf.ThreadPoolExecutor(a.jobs) as ex: list(ex.map(lambda i: model(i, 3, 900, False), ids))
    done.clear()
    for l in open(rows, encoding="ascii"):
        f = l.rstrip("\n").split(";")
        if len(f) >= 5 and not l.startswith("#"): done.setdefault((f[1], f[0]), []).append(f)
    for i in dict.fromkeys(again): model(i, 10, 900, True)
    say("# end"); print("result file: rows.csv in the --out folder")


main()
