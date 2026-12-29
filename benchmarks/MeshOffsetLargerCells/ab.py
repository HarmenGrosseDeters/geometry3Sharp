# Master's MeshOffset against its option LargerCells (#3201), in turn on one machine, one process per run. Called by ../MeshOffsetThingi/thingi_sdf_offset.py on this
# branch, so that the workflow mesh-offset-thingi.yml (plan, guard, fetch, artifacts) can be used as it is.
import json, os, statistics, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
MASTER = "b6425467aeded193da95d52b608e8ac2002ca960"
ROUNDS = 3
CANARY = ("42606", "Outward", 1531680)

def sh(*a, cwd=None):
    subprocess.run(a, cwd=cwd, check=True)

def build():
    tmp = os.environ.get("RUNNER_TEMP") or tempfile.mkdtemp()
    lib = os.path.join(tmp, "master")
    if not os.path.isdir(lib):
        sh("git", "init", "-q", lib)
        sh("git", "fetch", "-q", "--depth", "1", "https://github.com/HarmenGrosseDeters/geometry3Sharp", MASTER, cwd=lib)
        sh("git", "checkout", "-q", "FETCH_HEAD", cwd=lib)
    proj, tools = os.path.join(HERE, "MeshOffsetLargerCells.csproj"), {}
    for arm, props in (("master", [f"-p:Lib={lib}"]), ("new", ["-p:Larger=true"])):
        out = os.path.join(tmp, "tool-" + arm)
        obj = os.path.join(HERE, "obj")
        if os.path.isdir(obj):
            subprocess.run(["rm", "-rf", obj], check=True)      # (the two builds have the same intermediate folder)
        sh("dotnet", "build", proj, "-c", "Release", "-v", "q", "-nologo", "-o", out, *props)
        tools[arm] = os.path.join(out, "MeshOffsetLargerCells.dll")
    for arm, where in (("master", lib), ("new", HERE)):
        print(arm, subprocess.run(["git", "rev-parse", "HEAD"], cwd=where, capture_output=True, text=True).stdout.strip(), flush=True)
    return tools

def run(cases, mesh_path, out, timeout):
    tools, k = build(), 0
    for n in range(1, ROUNDS + 1):
        for i, c in enumerate(cases):
            for arm in (("master", "new") if (i + n) % 2 else ("new", "master")):
                try:
                    p = subprocess.run(["dotnet", tools[arm], mesh_path(c["id"]), c["mode"], str(c["fraction"])] + (["canary"] if c["id"] == CANARY[0] else []), capture_output=True, text=True, timeout=timeout)
                    got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
                    r = got[0] if p.returncode == 0 and got else {"arm": arm, "status": "process failed"}
                except subprocess.TimeoutExpired:
                    r = {"arm": arm, "status": "timeout"}
                r.update({"round": n, "id": c["id"], "mode": c["mode"], "fraction": c["fraction"]})
                with open(out, "a") as f:
                    f.write(json.dumps(r) + "\n")
                print("AB " + json.dumps(r, separators=(",", ":")), flush=True)

    # then the independent judge, once per case, and the same model 1024 times as large
    for c in cases:
        for arm in ("master", "new"):
            try:
                p = subprocess.run(["dotnet", tools[arm], mesh_path(c["id"]), c["mode"], str(c["fraction"])] + (["canary"] if c["id"] == CANARY[0] else []) + ["judge"], capture_output=True, text=True, timeout=3 * timeout)
                got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
                r = got[0] if p.returncode == 0 and got else {"status": "process failed", "error": p.stderr.strip().split("\n")[0][:120]}
            except subprocess.TimeoutExpired:
                r = {"status": "timeout"}
            r.update({"arm": "judge_" + arm, "round": 0, "id": c["id"], "mode": c["mode"], "fraction": c["fraction"]})
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print("AB " + json.dumps(r, separators=(",", ":")), flush=True)

def summary(paths):
    rows = [json.loads(l) for p in paths for l in open(p)]
    by = {}
    for r in rows:
        by.setdefault((r["id"], r["mode"]), {}).setdefault(r["arm"], []).append(r)
    canary = by.pop((CANARY[0], CANARY[1]), {})
    by.pop((CANARY[0], "Inward"), None)
    ok = bool(canary) and all(r.get("result_tris") == CANARY[2] for r in canary.get("master", [{}]))
    print("## Large cells against master\n\nCanary " + ("PASS" if ok else "FAIL") + f": {CANARY[0]} outward, master {[r.get('result_tris') for r in canary.get('master', [])]}, expected {CANARY[2]}\n")
    print("| model | side | master ms | new ms | factor | larger cells | triangles | certified | complete | below 1 degree | judge | scaled same |\n" + "|---" * 12 + "|")
    pairs, lost, same = [], [], True
    for (i, mode), a in sorted(by.items(), key=lambda x: (int(x[0][0]), x[0][1])):
        m, n = a.get("master", []), a.get("new", [])
        if len(m) != ROUNDS or len(n) != ROUNDS or any("ms" not in r for r in m + n):
            print(f"| {i} | {mode} | {[r['status'] for r in m]} | {[r['status'] for r in n]} | not counted | | | | | | | |")
            lost.append((i, mode, "no result"))
            continue
        same &= len({r["hash"] for r in m}) == 1 and len({r["hash"] for r in n}) == 1
        j = (a.get("judge_new") or [{"status": "no judge"}])[0]
        jm = (a.get("judge_master") or [{"status": "no judge"}])[0]
        print("OUT " + json.dumps({"id": i, "mode": mode, **{arm + "_" + k: x.get(k) for arm, x in (("master", jm), ("new", j)) for k in ("worst_off", "worst_gap", "off", "gap", "missing", "thin", "false_claim", "status")}}, separators=(",", ":")))
        same &= j.get("hash") is None or f"{j['hash']:X}" == n[0]["hash"]
        tm, tn = statistics.median(r["ms"] for r in m), statistics.median(r["ms"] for r in n)
        pairs.append((tm, tn, i))
        for what in ("certified", "complete", "free", "closed"):
            if m[0][what] and not n[0][what]:
                lost.append((i, mode, what))
        print(f"| {i} | {mode} | {tm:.0f} | {tn:.0f} | {tn / max(1, tm):.2f} | {n[0].get('used')} | {m[0]['result_tris']} / {n[0]['result_tris']} | {m[0]['certified']} / {n[0]['certified']} | {m[0]['complete']} / {n[0]['complete']} | "
              f"{100 * m[0]['below1'] / max(1, m[0]['result_tris']):.3f} % / {100 * n[0]['below1'] / max(1, n[0]['result_tris']):.3f} % | {j.get('false_claim', j.get('status'))} | {j.get('scaled_same')} |")
    if not pairs:
        return
    def factor(ps): return sum(p[1] for p in ps) / max(1, sum(p[0] for p in ps))
    models = {i: factor([p for p in pairs if p[2] == i]) for i in {p[2] for p in pairs}}
    best, worst = min(models, key=models.get), max(models, key=models.get)
    print(f"\nSum {factor(pairs):.3f} (median time of {ROUNDS} rounds per case, {len(pairs)} cases), median case {statistics.median(p[1] / p[0] for p in pairs):.3f}, "
          f"without the best model {best}: {factor([p for p in pairs if p[2] != best]):.3f}, without the worst {worst}: {factor([p for p in pairs if p[2] != worst]):.3f}")
    for k in range(1, ROUNDS + 1):
        t = {arm: sum(r["ms"] for a in by.values() for r in a.get(arm, []) if r["round"] == k and "ms" in r) for arm in ("master", "new")}
        print(f"\nRound {k}: {t['new'] / t['master']:.3f} ({t['master'] / 1000:.0f} s, {t['new'] / 1000:.0f} s)")
    print(f"\nLost against master: {lost or 'nothing'}. Every version gives the same mesh in all rounds: {same}")
