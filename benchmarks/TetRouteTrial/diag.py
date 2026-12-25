"""RUN BRANCH ONLY (#2964): census of the flat tets left by FinishSurfaceTolerance, with fTetWild (black box) beside. diag.py --out <dir> --ids a,b
census.csv holds model ids and numbers only; meshes are deleted after use."""
import argparse, os, subprocess, sys, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__)); URL = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/%s.stl"


def run(cmd, limit, cwd):
    env = dict(os.environ, DOTNET_PROCESSOR_COUNT="4", DOTNET_CLI_TELEMETRY_OPTOUT="1")
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=limit, env=env, cwd=cwd, text=True)
    except subprocess.TimeoutExpired:
        return None
    return p.stdout if p.returncode == 0 else None


def main():
    a = argparse.ArgumentParser(); a.add_argument("--out", required=True); a.add_argument("--ids", required=True); a = a.parse_args()
    work = os.path.abspath(a.out); os.makedirs(work, exist_ok=True); out = os.path.join(work, "census.csv")
    dll = {}
    for n in ("census", "judge"):
        p = subprocess.run(["dotnet", "build", os.path.join(HERE, n), "-c", "Release", "-v", "q", "-nologo"], stdout=subprocess.PIPE, text=True)
        if p.returncode: sys.exit("BUILD FAILED\n" + p.stdout[-1500:])
        dll[n] = os.path.join(HERE, n, "bin", "Release", "net10.0", n + ".dll")

    def say(line):
        with open(out, "a") as f: f.write(line + "\n")
        print(line[:200], flush=True)

    # canaries: without the finishing run the cylinder has flat tets, one per FLAT line, and more running removes them; the fin has a sharp edge of 2.25 degrees
    c = run(["dotnet", dll["census"], "cyl0", "cyl0"], 900, work) or ""; f = run(["dotnet", dll["census"], "fin", "fin"], 900, work) or ""
    for l in (c + f).splitlines(): say("canary;" + l)
    if "FLATCHECK;2;2" not in c or "slide1 env1:0 " not in c or "SHARP;1;2.2508" not in f: say("# INVALID RUN: a canary is wrong"); sys.exit(1)
    for i in [x for x in a.ids.split(",") if x]:
        src = os.path.join(work, i + ".stl")
        for k in range(6):
            try:
                urllib.request.urlretrieve(URL % i, src); break
            except OSError: time.sleep(10 * (k + 1))
        if not os.path.exists(src): say("%s;MISSING" % i); continue
        surf, ft = os.path.join(work, i + ".surf"), os.path.join(work, i + ".ft")
        t = time.time(); ok = run(["dotnet", dll["judge"], "out", src, surf, i], 600, work)
        if ok is not None: run([sys.executable, "-I", os.path.join(HERE, "ftetwild_blackbox.py"), surf, ft, "0.001"], 900, work)
        say("%s;FT;%s;%.0f" % (i, "ok" if os.path.exists(ft) else "none", time.time() - t))
        r = run(["dotnet", dll["census"], src, i, ft], 1200, work)
        for l in (r or "HEAD;none").splitlines(): say("%s;%s" % (i, l))
        for p in (src, surf, ft):
            if os.path.exists(p): os.remove(p)
    say("# end")


main()
