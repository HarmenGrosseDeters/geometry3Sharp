# MeshOffset with default settings on fresh models, with the judge of Program.cs. Called by ../MeshOffsetThingi/thingi_sdf_offset.py on this branch, so that the
# workflow mesh-offset-thingi.yml (plan, guard, fetch, artifacts) can be used as it is.
import json, os, statistics, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
CANARY = ("42606", "Outward", 0.005, 1531680)

def run(cases, mesh_path, out, timeout):
    subprocess.run(["dotnet", "build", HERE, "-c", "Release", "-v", "q", "-nologo"], check=True)
    tool = os.path.join(HERE, "bin", "Release", "net10.0", "MeshOffsetRobust.dll")
    for c in cases:
        try:
            p = subprocess.run(["dotnet", tool, mesh_path(c["id"]), c["mode"], str(c["fraction"])], capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            r = got[0] if p.returncode == 0 and got else {"status": "process failed", "error": p.stderr.strip().split("\n")[0][:120]}
        except subprocess.TimeoutExpired:
            r = {"status": "timeout"}
        r.update({"id": c["id"], "mode": c["mode"], "fraction": c["fraction"]})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("RB " + json.dumps(r, separators=(",", ":")), flush=True)

def summary(paths):
    rows = [json.loads(l) for p in paths for l in open(p)]
    can = [r for r in rows if (r["id"], r["mode"], float(r["fraction"])) == CANARY[:3]]
    print("## MeshOffset, default settings, fresh models, independent judge\n\nCanary " + ("PASS" if can and all(r.get("result_tris") == CANARY[3] for r in can) else "FAIL") + f": {CANARY[0]} {CANARY[1]} {[r.get('result_tris') for r in can]}, expected {CANARY[3]}\n")
    rows = [r for r in rows if r["id"] != CANARY[0]]
    print("| side | distance | cases | success | certified | complete | incomplete, says so | empty | refused | no result | false claims | >= 20 s | median s | longest s |\n" + "|---" * 14 + "|")
    for key in sorted({(r["mode"], float(r["fraction"])) for r in rows}):
        x = [r for r in rows if (r["mode"], float(r["fraction"])) == key]
        s = [r for r in x if r["status"] == "Success"]; t = sorted(r["ms"] / 1000 for r in x if "ms" in r)
        n = lambda f, y=s: sum(1 for r in y if f(r))
        none = n(lambda r: r["status"] in ("timeout", "process failed"), x); empty = n(lambda r: r["status"] == "Empty", x)
        print(f"| {key[0]} | {key[1]} | {len(x)} | {len(s)} | {n(lambda r: r['certified'])} | {n(lambda r: r['complete'])} | {n(lambda r: not r['complete'])} | {empty} | {len(x) - len(s) - none - empty} | {none} | "
              f"{n(lambda r: r.get('false_claim'), x)} | {sum(v >= 20 for v in t)} | {statistics.median(t) if t else 0:.1f} | {max(t, default=0):.0f} |")
    c = [r for r in rows if r.get("certified")]; mv = [r for r in c if r.get("move_side", 0) > 1.000001]
    print(f"\nPlanted faults seen: holes {sum(bool(r.get('hole_seen')) for r in c)} of {sum('hole_seen' in r for r in c)}, moved vertices {sum(bool(r['move_seen']) for r in mv)} of {len(mv)}\n")
    for r in rows:
        if r.get("false_claim") or r["status"] not in ("Success", "Empty"):
            print("- " + ", ".join(f"{k} {r[k]}" for k in ("id", "mode", "fraction", "status", "false_claim", "error", "off", "worst_off", "side", "gap", "worst_gap", "missing", "thin", "certified", "ms") if r.get(k) not in (None, "")))
