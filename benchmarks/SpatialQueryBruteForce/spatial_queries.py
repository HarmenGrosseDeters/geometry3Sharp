# Spatial queries against brute force on Thingi10K, with times (driver of Program.cs, issue #3369). Nothing of the data is part of the repository:
# the models are fetched at run time into a directory outside it, and the rows hold ids, sizes, counts, times and query results only.
#
#   python3 spatial_queries.py plan <cases.jsonl> [--sets clean,selfint] [--count N] [--max-tris T] [--queries Q] [--shard I --shards K]
#           N models per set in the seeded order, the shard I of K; every shard starts with the two canary cases (a procedural sphere, once as it
#           is and once with damaged brute-force answers)
#   python3 spatial_queries.py fetch <dir> <cases.jsonl>
#   python3 spatial_queries.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool SpatialQueryBruteForce.dll]
#           one process per case; every row is also printed as "row| {json}" so a killed job keeps its rows in the log; resumes
#   python3 spatial_queries.py summary <rows.jsonl | job.log>...   disagreements and times per query kind; exit code 1 if a canary is wrong
import argparse, json, os, statistics, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))   # (also under python3 -I)
import thingi_pairs as tp

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SEED = 20261222
SETS = ("clean", "selfint")
CANARIES = ("canary", "canary-plant")
CANARY_TRIS = 1452
KINDS = 31          # query kinds on the canary; a change of Program.cs that adds or drops one changes this number
SIZE_BINS = (10000, 100000)
# the brute force of these reuses answers computed for another kind (or has none, the hull): no factor
NO_BRUTE_TIME = ("hull.points_outside", "tree.fast_winding", "tree.first_hit", "tree.is_inside", "treepair.all_intersections", "treepair.intersects")

def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def plan(out, sets, count, max_tris, queries, shard, shards):
    cases = [{"case": c, "set": "canary", "id": c, "tris": CANARY_TRIS, "queries": queries} for c in CANARIES]
    taken = set()
    for s in sets:
        tris = {k: n for k, n in (tp.read_clean() if s == "clean" else [(k, n) for k, n, _ in tp.read_selfint()])}
        pool = seeded([k for k in tris if tris[k] <= max_tris and k not in taken], SEED)[:count]
        taken.update(pool)
        cases += [{"case": f"{s}-{k}", "set": s, "id": k, "tris": tris[k], "queries": queries} for k in pool[shard::shards]]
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
    ids = sorted({c["id"] for c in load_cases(cases) if c["set"] != "canary"}, key=int)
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
            mesh = ["canary"] if c["set"] == "canary" else [mesh_path(d, c["id"])]
            args = mesh + [str(c["queries"]), str(max(10, timeout // 2))] + (["--plant"] if c["case"] == "canary-plant" else [])
            p = subprocess.run(["dotnet", tool] + args, capture_output=True, text=True, timeout=timeout)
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

def canary_faults(rows):
    """why the run is invalid: the sphere must agree on every kind, the sphere with damaged answers must disagree on every kind"""
    faults = []
    for name in CANARIES:
        found = [r for r in rows if r["case"] == name]
        if not found:
            faults.append(f"{name}: no row")
        for r in found:
            kinds = r.get("kinds", {})
            if r["verdict"] != "ok" or r["tris"] != CANARY_TRIS or len(kinds) != KINDS or r.get("truncated"):
                faults.append(f"{name}: verdict {r['verdict']}, {r['tris']} triangles, {len(kinds)} kinds, truncated {r.get('truncated')}")
                continue
            wrong = sorted(k for k, v in kinds.items() if (v["bad"] == 0) == (name == "canary-plant"))
            if wrong:
                faults.append(f"{name}: {'no disagreement' if name == 'canary-plant' else 'disagreement'} in {', '.join(wrong)}")
    return faults

def size_bin(tris):
    return sum(1 for b in SIZE_BINS if tris >= b)

def summary(paths):
    rows = [r for r in load_rows(paths) if "case" in r]
    faults = canary_faults(rows)          # (before the dedup: every shard has its canaries)
    seen, models = set(), []
    for r in rows:
        if r["set"] != "canary" and r["case"] not in seen:
            seen.add(r["case"]); models.append(r)
    print(f"## Spatial queries against brute force on Thingi10K ({len(models)} models)\n")
    if faults:
        print("**RUN INVALID, canary wrong:** " + "; ".join(sorted(set(faults))) + "\n")
    ok = [r for r in models if r["verdict"] == "ok"]
    print(f"{len(ok)} with a result, {sum(1 for r in ok if r.get('truncated'))} of them stopped early on the time budget, {len(models) - len(ok)} without.\n")
    names = sorted({k for r in ok for k in r["kinds"]})
    bins = ["<10k", "10k-100k", ">=100k"]
    print("Time is the median over the models of the mean per query; `factor` is brute force over the structure (above 1 the structure is faster; empty where the brute force has no time of its own).\n")
    print("| query kind | queries | disagreements | models with one | " + " | ".join(f"us {b}" for b in bins) + " | " + " | ".join(f"factor {b}" for b in bins) + " |")
    print("|---|" + "---|" * (3 + 2 * len(bins)))
    for k in names:
        has = [r for r in ok if k in r["kinds"]]
        times, factors = [], []
        for i in range(len(bins)):
            sub = [r["kinds"][k] for r in has if size_bin(r["tris"]) == i]
            times.append(f"{statistics.median(v['tree_us'] for v in sub):.3g}" if sub else "")
            sub = [] if k in NO_BRUTE_TIME else sub
            factors.append(f"{statistics.median(v['brute_us'] / max(v['tree_us'], 1e-3) for v in sub):.3g}" if sub else "")
        print(f"| {k} | {sum(r['kinds'][k]['n'] for r in has)} | {sum(r['kinds'][k]['bad'] for r in has)} | {sum(1 for r in has if r['kinds'][k]['bad'])} | "
              + " | ".join(times + factors) + " |")
    print("\n| tris | models | median tree build ms | winding cache ms | fast winding cache ms |\n|---|---|---|---|---|")
    for i, b in enumerate(bins):
        sub = [r for r in ok if size_bin(r["tris"]) == i]
        if sub:
            med = lambda key: f"{statistics.median(r[key] for r in sub):.3g}"
            print(f"| {b} | {len(sub)} | {med('build_ms')} | {med('winding_build_ms')} | {med('fast_winding_build_ms')} |")
    wrong = [(r, k, v) for r in ok for k, v in r["kinds"].items() if v["bad"]]
    if wrong:
        print("\n### Disagreements (first 40)\n\n| set | id | tris | closed | kind | bad of n | first |\n|---|---|---|---|---|---|---|")
        for r, k, v in wrong[:40]:
            print(f"| {r['set']} | {r['id']} | {r['tris']} | {r.get('closed')} | {k} | {v['bad']} of {v['n']} | {v['example']} |")
    rest = [r for r in models if r["verdict"] != "ok"]
    if rest:
        print("\n### Cases without a result\n\n| set | id | tris | verdict | detail |\n|---|---|---|---|---|")
        for r in sorted(rest, key=lambda r: (r["set"], int(r["id"]))):
            detail = str(r.get("error", ""))[-80:].replace("\n", " ").replace("|", "/")
            print(f"| {r['set']} | {r['id']} | {r['tris']} | {r['verdict']} | {detail} |")
    return 1 if faults else 0

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--sets", default="clean,selfint"); p.add_argument("--count", type=int, default=5)
    p.add_argument("--max-tris", type=int, default=300000); p.add_argument("--queries", type=int, default=200)
    p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=240)
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "SpatialQueryBruteForce.dll"))
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        sets = [x for x in a.sets.split(",") if x]
        if not sets or any(s not in SETS for s in sets):
            sys.exit("sets must be clean and/or selfint")
        if not 0 <= a.shard < a.shards:
            sys.exit("shard must be in [0, shards)")
        plan(a.out, sets, a.count, a.max_tris, a.queries, a.shard, a.shards)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    else: sys.exit(summary(a.paths))

if __name__ == "__main__":
    main()
