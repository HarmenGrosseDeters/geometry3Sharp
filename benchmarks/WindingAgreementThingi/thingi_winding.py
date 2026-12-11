# FastWindingNumber against the exact WindingNumber on Thingi10K (driver of Program.cs). Nothing of the data is part of the repository: the models
# are fetched at run time into a directory outside it, and the rows hold ids, sizes, counts and times only.
#
#   python3 thingi_winding.py plan <cases.jsonl> [--sets clean,selfint] [--count N] [--max-tris T] [--min-tris T] [--points P] [--shard I --shards K]
#           N models per set (clean: benchmarks/BooleanComparison/thingi-pairs/clean_models.csv; selfint: selfint_models.csv) in a SplitMix64 order
#           (seed 20261211, a prefix does not depend on N), the shard I of K (round robin); 1 case = 1 model = 1 process
#   python3 thingi_winding.py fetch <dir> <cases.jsonl>       the models of the cases -> <dir>/meshes (huggingface)
#   python3 thingi_winding.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool WindingAgreementThingi.dll]
#           one process per model; every row is also printed as "row| {json}" so a killed job keeps its rows in the log; resumes; a case over the
#           timeout gets the verdict "timeout"
#   python3 thingi_winding.py summary <rows.jsonl | job.log>...   mismatch rates by point class, distance bin and beta; the worst models
import argparse, json, os, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))   # (also under python3 -I)
import thingi_pairs as tp
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SEED = 20261211
SETS = ("clean", "selfint")
BIN_NAMES = ["<1e-5", "<1e-4", "<1e-3", "<1e-2", "<1e-1", ">=1e-1"]    # distance to the surface over the bounding box diagonal
CLASSES = ("uniform", "near", "grid")

def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def plan(out, sets, count, max_tris, min_tris, points, shard, shards):
    cases = []
    for s in sets:
        tris = {k: n for k, n in (tp.read_clean() if s == "clean" else [(k, n) for k, n, _ in tp.read_selfint()])}
        pool = seeded([k for k in tris if min_tris <= tris[k] <= max_tris], SEED)[:count]
        for k in pool[shard::shards]:
            cases.append({"case": f"{s}-{k}", "set": s, "id": k, "tris": tris[k], "points": points})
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
    """rows of jsonl files and of job logs ("row| {json}" lines, with or without the runner's timestamp prefix)"""
    rows = []
    for p in paths:
        with open(p, errors="replace") as f:
            for l in f:
                i = l.find("row| ")
                l = l[i + 5:] if i >= 0 else l
                l = l.strip()
                if l.startswith("{"):
                    try:
                        rows.append(json.loads(l))
                    except ValueError:
                        pass
    return rows

def run(cases, d, out, timeout, tool):
    done = {r["case"] for r in load_rows([out])} if os.path.exists(out) else set()
    for c in load_cases(cases):
        if c["case"] in done:
            continue
        t0 = time.time()
        try:
            p = subprocess.run(["dotnet", tool, mesh_path(d, c["id"]), str(c["points"]), str(max(10, timeout // 2))], capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            if p.returncode != 0 or not got:
                got = [{"verdict": "process failed", "error": (p.stderr or "")[-300:]}]
        except subprocess.TimeoutExpired:
            got = [{"verdict": "timeout", "timeout_s": timeout}]
        r = got[0]
        r.update({"case": c["case"], "set": c["set"], "id": c["id"], "tris": r.get("tris", c["tris"]), "wall_s": round(time.time() - t0, 1)})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)

def summary(paths):
    seen, rs = set(), []
    for r in load_rows(paths):
        if "case" in r and r["case"] not in seen:
            seen.add(r["case"]); rs.append(r)
    print(f"## FastWindingNumber against the exact winding number on Thingi10K ({len(rs)} models)\n")
    print("A point is wrong when `(fast > 0.5) != (exact > 0.5)`, the inside/outside decision of Solidify, repair and contouring. A clear mismatch has "
          "|exact - 0.5| >= 0.25 (near 0.5 either answer is defensible). Distance is to the surface over the bounding box diagonal; beta 1.5 is the "
          "Solidify default, 2.0 the tree's default. Classes: `uniform` (box grown 10 %), `near` (surface points moved by 1e-5 .. 5e-2 diagonals), "
          "`grid` (nodes of the Solidify lattice next to the surface).\n")
    by = defaultdict(int)
    for r in rs:
        by[(r["set"], r["verdict"])] += 1
    print("| set | " + " | ".join(sorted({v for _, v in by})) + " |")
    print("|---|" + "---|" * len({v for _, v in by}))
    vs = sorted({v for _, v in by})
    for s in sorted({s for s, _ in by}):
        print(f"| {s} | " + " | ".join(str(by[(s, v)]) for v in vs) + " |")
    ok = [r for r in rs if r["verdict"] == "ok"]
    trunc = sum(1 for r in ok if r.get("truncated"))
    if trunc:
        print(f"\n{trunc} models stopped early on their time budget (fewer points).")
    for s in sorted({r["set"] for r in ok}):
        sub = [r for r in ok if r["set"] == s]
        print(f"\n### {s} ({len(sub)} models, {sum(1 for r in sub if r.get('closed'))} closed)\n")
        agg = defaultdict(lambda: [0, 0, 0, 0.0, set(), set()])   # n, mis, clear, max_err, models with mis, models with clear
        for r in sub:
            for b in r.get("bins", []):
                a = agg[(b["beta"], b["cls"], b["bin"])]
                a[0] += b["n"]; a[1] += b["mis"]; a[2] += b["clear"]; a[3] = max(a[3], b["max_err"])
                if b["mis"]: a[4].add(r["id"])
                if b["clear"]: a[5].add(r["id"])
        print("| beta | class | distance | points | mismatches | % | clear | clear % | models with clear | max abs error |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for (beta, cls, bin), a in sorted(agg.items(), key=lambda t: (t[0][0], CLASSES.index(t[0][1]), t[0][2])):
            print(f"| {beta} | {cls} | {BIN_NAMES[bin]} | {a[0]} | {a[1]} | {100 * a[1] / a[0]:.3f} | {a[2]} | {100 * a[2] / a[0]:.3f} | {len(a[5])} | {a[3]:.3g} |")
        t = [(sum(b["clear"] for b in r.get("bins", []) if b["beta"] == 1.5), r) for r in sub]
        t = sorted([x for x in t if x[0]], key=lambda x: -x[0])[:15]
        print(f"\nModels with the most clear mismatches at beta 1.5 (of {len(sub)}; none above this list): ")
        print("\n| id | tris | closed | clear (beta 1.5) | worst: class, distance/diag, exact, fast, beta |")
        print("|---|---|---|---|---|")
        for n, r in t:
            w = (r.get("worst") or [{}])[0]
            print(f"| {r['id']} | {r['tris']} | {r.get('closed')} | {n} | {w.get('cls', '')}, {w.get('dist', 0):.2g}, {w.get('exact', 0):.3g}, {w.get('fast', 0):.3g}, {w.get('beta', '')} |")
        ex, fa = sum(r.get("exact_ms", 0) for r in sub), sum(r.get("fast_ms", 0) for r in sub)
        print(f"\nTime over all queries of the set: exact {ex / 1000:.1f} s, fast (both betas) {fa / 1000:.1f} s.")
    bad = [r for r in rs if r["verdict"] != "ok"]
    if bad:
        print("\n### Cases without a result\n\n| set | id | tris | verdict | detail |\n|---|---|---|---|---|")
        for r in sorted(bad, key=lambda r: (r["set"], int(r["id"]))):
            print(f"| {r['set']} | {r['id']} | {r['tris']} | {r['verdict']} | {str(r.get('error', ''))[:80]} |")
    return 0

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--sets", default="clean,selfint"); p.add_argument("--count", type=int, default=300)
    p.add_argument("--max-tris", type=int, default=100000); p.add_argument("--min-tris", type=int, default=12); p.add_argument("--points", type=int, default=600)
    p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=240)
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "WindingAgreementThingi.dll"))
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        sets = [x for x in a.sets.split(",") if x]
        if not sets or any(s not in SETS for s in sets):
            sys.exit("sets must be clean and/or selfint")
        if not 0 <= a.shard < a.shards:
            sys.exit("shard must be in [0, shards)")
        plan(a.out, sets, a.count, a.max_tris, a.min_tris, a.points, a.shard, a.shards)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    else: sys.exit(summary(a.paths))

if __name__ == "__main__":
    main()
