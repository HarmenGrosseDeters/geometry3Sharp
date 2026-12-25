#!/usr/bin/env python3
"""RUN BRANCH ONLY (#2964): FinishSurfaceTolerance on the ids of ids.txt, SurfaceTolerance = 0.001. Arms per model, in turn on one machine: the parent commit, the option off,
the option on, and fTetWild (pytetwild 0.4.2, black box, epsilon 1e-3). Linux; Python 3, .NET 10, pip install pytetwild==0.4.2 pyvista.

  python benchmarks/TetRouteTrial/run.py --out <folder outside the repository> --base <checkout of the parent> [--ids a,b]

rows.csv holds model ids and numbers only; meshes are deleted after use.
"""
import shutil, argparse, concurrent.futures as cf, hashlib, math, os, platform, subprocess, sys, threading, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__)); URL = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/%s.stl"
ARMS = ("master", "off", "on", "ftetwild")
DLL = {}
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
    """arm: master (the route program built against master), off, on, ftetwild (black box, report only)"""
    o = os.path.join(work, "%s.%s.tet" % (name, arm)); t0 = time.time(); judged = "canary.stl" if source == "canary" else source
    if arm == "ftetwild":
        surf = os.path.join(work, name + ".surf"); run([DLL["judge"], "out", judged, surf, name], 600, 10, work)
        try:
            p = subprocess.run([sys.executable, "-I", os.path.join(HERE, "ftetwild_blackbox.py"), surf, o, "0.001"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=limit, cwd=work, text=True)
            lines = [l for l in p.stdout.splitlines() if l.startswith("ftetwild ")]
            s = "%s,%s" % (name, lines[-1]) if p.returncode == 0 and lines else "NO_ROW:exit %d" % p.returncode
        except subprocess.TimeoutExpired:
            s = "NO_ROW:time"
        if os.path.exists(surf): os.remove(surf)
    else:
        s = run([DLL[arm], source, name, o, arm], limit, gb, work)
    sec = time.time() - t0; row = "NONE"; digest = "-"
    if os.path.exists(o):
        digest = hashlib.sha256(open(o, "rb").read()).hexdigest()[:16]
        row = run([DLL["judge"], "judge", judged, o, name], 600, 10, work); os.remove(o)
    return "%s;%s;%.1f;%s;%s;%s" % (arm, name, sec, s, row, digest)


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
    a = argparse.ArgumentParser(); a.add_argument("--out", required=True); a.add_argument("--count", type=int, default=100); a.add_argument("--jobs", type=int, default=1); a.add_argument("--base", required=True, help="checkout of the parent commit"); a.add_argument("--ids", default="")
    a = a.parse_args(); work = os.path.abspath(a.out); os.makedirs(work, exist_ok=True); rows = os.path.join(work, "rows.csv")
    routebase = os.path.join(os.path.abspath(a.base), "benchmarks", "TetRouteTrial", "route")
    shutil.copytree(os.path.join(HERE, "route"), routebase, dirs_exist_ok=True, ignore=shutil.ignore_patterns("bin", "obj"))
    for key, folder, name in (("off", os.path.join(HERE, "route"), "route"), ("judge", os.path.join(HERE, "judge"), "judge"), ("master", routebase, "route")):
        DLL[key] = os.path.join(folder, "bin", "Release", "net10.0", name + ".dll")
        if os.path.exists(DLL[key]): os.remove(DLL[key])          # (a failed build must not leave the old program in place)
        p = subprocess.run(["dotnet", "build", folder, "-c", "Release", "-v", "q", "-nologo"], stdout=subprocess.PIPE, text=True)
        if p.returncode or not os.path.exists(DLL[key]): sys.exit("BUILD FAILED\n" + p.stdout[-1500:])
    DLL["on"] = DLL["off"]
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=HERE, stdout=subprocess.PIPE, text=True).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=HERE, stdout=subprocess.PIPE, text=True).stdout.strip()
    if dirty: sys.exit("the checkout has changes")

    def say(line):
        with lock:
            with open(rows, "a", encoding="ascii", errors="replace") as f: f.write(line + "\n")
            print(line[:230], flush=True)
    say("# commit %s, %s, .NET %s, %d jobs" % (commit, platform.system(), subprocess.run(["dotnet", "--version"], stdout=subprocess.PIPE, text=True).stdout.strip(), a.jobs))
    good = True; flat = {}
    for arm, src in (("on", "canary"), ("on", "slab"), ("off", "slab"), ("master", "cyl"), ("off", "cyl"), ("on", "cyl"), ("ftetwild", "cyl")):
        r = one(arm, src, src, work, 900, 10); say("# canary " + r); f = r.split(";"); d = numbers(f[4])
        ok = d.get("valid", "").strip() == "yes" and number(d, "ve") <= 0.05 if arm != "ftetwild" else number(d, "min") > 0
        if src == "canary": ok = ok and ",Success,ROUTE," in r and 5e-4 < number(d, "dist") <= 1.1e-3 and number(d, "p1") >= 5
        if src == "cyl" and arm != "ftetwild": flat[arm] = (number(d, "below5"), f[5]); ok = ok and ",Success,ROUTE," in r
        if not ok: say("# wrong canary: %s %s" % (arm, src))
        good = good and ok
    # the known gain: the finishing run leaves fewer flat tets on the cylinder; "off" gives master's tets
    if not (good and flat["on"][0] < flat["off"][0] and flat["off"][1] == flat["master"][1]): good = False
    if os.path.exists(os.path.join(work, "canary.stl")): os.remove(os.path.join(work, "canary.stl"))
    if not good: say("# INVALID RUN: a canary is wrong"); sys.exit(1)
    say("# canaries as expected")

    done = {}
    for l in open(rows, encoding="ascii"):
        f = l.rstrip("\n").split(";")
        if len(f) >= 6 and not l.startswith("#"): done.setdefault((f[1], f[0]), []).append(f)
    answered = lambda i, w: any(not r[3].startswith("NO_ROW") and not r[4].startswith("NO_ROW") for r in done.get((i, w), []))
    ids = [x for x in a.ids.split(",") if x] or open(os.path.join(HERE, "ids.txt")).read().split()[:a.count]
    again = []

    def model(i, gb, limit, last):
        todo = [w for w in ARMS if not answered(i, w) and not any(r[-1] == "alone" for r in done.get((i, w), []))]
        if not todo: return
        f = fetch(i, work)
        if f is None: say("# %s MISSING_MESH" % i); return
        try:
            for w in todo:
                r = one(w, f, i, work, 600 if w == "ftetwild" else limit, gb)
                if "NO_ROW" in r and not last:
                    with lock: again.append(i)
                    say("# first try " + r)
                else: say(r + (";alone" if last else ""))
        finally: os.remove(f)
    with cf.ThreadPoolExecutor(a.jobs) as ex: list(ex.map(lambda i: model(i, 3, 900, False), ids))
    done.clear()
    for l in open(rows, encoding="ascii"):
        f = l.rstrip("\n").split(";")
        if len(f) >= 6 and not l.startswith("#"): done.setdefault((f[1], f[0]), []).append(f)
    for i in dict.fromkeys(again): model(i, 10, 900, True)
    say("# end"); print("result file: rows.csv in the --out folder")


main()
