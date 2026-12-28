# MeshMiteredOffset on Thingi10K, judged by MiteredOffsetOracle (driver of Program.cs). Nothing of the data is part of the
# repository: the models are fetched at run time into a directory outside it, and the rows hold ids, sizes, verdicts and times only.
#
#   python3 thingi_offset.py plan <cases.jsonl> [--count N] [--max-tris T] [--min-tris T] [--fractions f1,f2,..] [--modes Outward,Inward]
#           [--ids 'a b'] [--shard I --shards K] [--cost-csv FILE]
#           N models of the clean list (benchmarks/BooleanComparison/thingi-pairs/clean_models.csv: closed, manifold, no degenerate
#           faces, no self-intersections) in a SplitMix64 order (seed 20261211, a prefix does not depend on N), the shard I of K
#           (round robin; with --cost-csv: whole models packed by their measured cost, see pack_models), each with every mode and every fraction of the bounding box diagonal (default 0.005,0.02,0.05; 1 case = 1 process)
#   python3 thingi_offset.py fetch <dir> <cases.jsonl>       the models of the cases -> <dir>/meshes (huggingface)
#   python3 thingi_offset.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool MeshMiteredOffsetThingi.dll]
#           one process per case; resumes (cases in out.jsonl are skipped); a case over the timeout gets the verdict "timeout"
#           --early-stop (default off): when the first case of a (model, mode, fraction) in the plan (the original frame, the first variant) ends in
#           timeout, error, load-failed or process failed, its other variants are not run and get the row verdict "skipped-original-failed"
#   python3 thingi_offset.py compare <rows of run 1>... --vs <rows of run 2>...
#           class flips of the other frames against the original frame, and the original-frame verdict changes, run 1 against run 2; REFUSES (exit 2) when the case sets
#           (model, mode, fraction, variant, order) of the two runs differ, so two runs on different models are never compared (2026-12-21)
#   python3 thingi_offset.py summary <out.jsonl|job.log>...  (a job log: its "row| <json>" lines, so a shard that lost its runner still counts) failure rates by mode and fraction, failure classes, one row per failing case
import argparse, csv, json, os, re, shlex, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))   # (also under python3 -I)
import thingi_pairs as tp
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SEED = 20261211
MODES = ("Outward", "Inward", "DoubleSided")
FRACTIONS = "0.005,0.02,0.05"
OK = ("ok", "empty")                       # empty: an Inward inset that consumed the solid (a correct answer, Compute() is true)
WRONG = ("oracle-fail", "not-clean")       # a Success whose result is wrong
REFUSED = ("refused", "repair-failed")     # a status other than Success / Empty (or repair failed under --repair-first): the library says no
BROKEN = ("error", "load-failed", "timeout", "process failed")
SKIPPED = "skipped-original-failed"        # --early-stop: not run because the original frame of the same case ended in BROKEN; never counted as ok, refused, wrong, broken or a flip

def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def read_sample_csv(path, strata=()):
    want = set(strata)
    out = []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            st = (r.get("stratum") or "").strip()
            if want and st not in want:
                continue
            fid = (r.get("file_id") or r.get("id") or "").strip()
            if not fid:
                continue
            if not fid.isdigit():
                sys.exit(f"sample_csv {path}: non-digit file_id {fid!r}")
            out.append((fid, st))
    return out

def read_cost_csv(path):
    """id,seconds rows (measured seconds of one model over all its cases); the header is optional"""
    cost = {}
    with open(path, encoding="utf-8") as f:
        for r in csv.reader(f):
            if len(r) >= 2 and r[0].strip().isdigit():
                cost[r[0].strip()] = float(r[1])
    return cost

def pack_models(pool, cost, shards):
    """whole models into shards, longest first onto the lightest shard (ties: lower shard index); a model without a measured cost counts as the median of the measured ones
    (no measured cost at all: every model weighs 1, which is a round robin in the order of the pool). Returns the list of shards, each a list of models in the order of the pool."""
    known = sorted(cost[k] for k in pool if k in cost)
    fallback = known[len(known) // 2] if known else 1.0
    weight = {k: cost.get(k, fallback) for k in pool}
    order = sorted(range(len(pool)), key=lambda i: (-weight[pool[i]], i))
    load = [0.0] * shards
    parts = [[] for _ in range(shards)]
    for i in order:
        j = min(range(shards), key=lambda j: (load[j], j))
        load[j] += weight[pool[i]]
        parts[j].append(i)
    return [[pool[i] for i in sorted(p)] for p in parts]

def plan(out, count, max_tris, min_tris, fractions, modes, shard, shards, ids=(), variants=(), sample_csv="", strata=(), cost_csv=""):
    tris = {k: n for k, n in tp.read_clean()}
    stratum_map = {}
    if ids:         # (named models: not restricted by the size limits; models outside the clean list get 0 triangles in the plan)
        pool = list(dict.fromkeys(ids))
        tris = {k: tris.get(k, 0) for k in pool}
    elif sample_csv:
        pairs = read_sample_csv(sample_csv, strata)
        pool = []
        for k, st in pairs:
            if k not in stratum_map:
                stratum_map[k] = st
                pool.append(k)
                if len(pool) >= count:
                    break
        tris = {k: tris.get(k, 0) for k in pool}
    else:
        pool = [k for k in seeded([k for k in tris if min_tris <= tris[k] <= max_tris], SEED)][:count]
    cases = []
    mine = pack_models(pool, read_cost_csv(cost_csv), shards)[shard] if cost_csv else pool[shard::shards]
    for k in mine:
        for m in modes:
            for f in fractions:
                base_case = {"id": k, "mode": m, "fraction": f, "tris": tris[k]}
                if k in stratum_map:
                    base_case["stratum"] = stratum_map[k]
                if not variants:
                    c = dict(base_case, case=f"{k}-{m}-{f}")
                    cases.append(c)
                for v, perm in variants:       # (#2363: the same case under a probe variant and an order of the input triangles)
                    c = dict(base_case, case=f"{k}-{m}-{f}-{v}-p{perm}", variant=v, perm=perm)
                    cases.append(c)
    with open(out, "w") as w:
        for c in cases:
            w.write(json.dumps(c) + "\n")
    # the inputs of the plan and the models of this shard travel with the rows (an artifact of the shard), so two runs can be checked for the same case set
    with open(out + ".meta.json", "w") as w:
        json.dump({"count": count, "max_tris": max_tris, "min_tris": min_tris, "fractions": list(fractions), "modes": list(modes), "ids": list(ids),
                   "variants": [list(v) for v in variants], "sample_csv": sample_csv, "strata": list(strata), "cost_csv": cost_csv, "shard": shard, "shards": shards,
                   "models": sorted({c["id"] for c in cases}, key=int)}, w, sort_keys=True)
    print(len(cases), "cases,", len({c["id"] for c in cases}), "models")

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

ROW_PREFIX = "row| "

def load_rows(paths):
    """the rows of rows.jsonl files, and of job logs: a line with "row| <json>" (after any prefix such as a timestamp)"""
    rows = []
    for p in paths:
        with open(p, errors="replace") as f:
            for l in f:
                i = l.find(ROW_PREFIX)
                try:
                    if i >= 0:
                        rows.append(json.loads(l[i + len(ROW_PREFIX):]))
                    elif l.startswith("{"):
                        rows.append(json.loads(l))
                except ValueError:
                    pass        # (a line cut by a killed job)
    return rows

# a case that needs more memory than the runner has must end as an OutOfMemory row, not take the runner down (2026-12-14: shards of the #2363 diagnostic were lost
# with 'runner lost communication' / shutdown signal on the heavy 0.05 cases); the managed heap is capped at 5 GiB of the 7 GiB of a hosted runner
CASE_ENV = dict(os.environ, DOTNET_GCHeapHardLimit="0x140000000")

def run(cases, d, out, timeout, tool, extra_args=(), early_stop=False):
    prior = load_rows([out]) if os.path.exists(out) else []
    done = {r["case"] for r in prior}
    # --early-stop: the first case of a (model, mode, fraction) in the plan is its original frame; the keys whose original frame ended in BROKEN skip the other variants
    first, broken_original = {}, set()
    for c in load_cases(cases):
        first.setdefault((c["id"], c["mode"], c["fraction"]), c["case"])
    if early_stop:
        broken_original = {(r["id"], r["mode"], r["fraction"]) for r in prior
                           if first.get((r["id"], r["mode"], r["fraction"])) == r["case"] and r["verdict"] in BROKEN}
    for c in load_cases(cases):
        if c["case"] in done:
            continue
        key = (c["id"], c["mode"], c["fraction"])
        if early_stop and "variant" in c and first[key] != c["case"] and key in broken_original:
            r = {"verdict": SKIPPED, "case": c["case"], "id": c["id"], "mode": c["mode"], "fraction": c["fraction"], "tris": c["tris"], "wall_s": 0,
                 "variant": c["variant"], "perm": c["perm"]}
            if "stratum" in c:
                r["stratum"] = c["stratum"]
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print(c["case"], r["verdict"], flush=True)
            print(ROW_PREFIX + json.dumps(r, separators=(",", ":")), flush=True)
            continue
        t0 = time.time()
        try:
            extra = (["4", "--variant", c["variant"], "--perm", str(c["perm"])] if "variant" in c else []) + list(extra_args)
            p = subprocess.run(["dotnet", tool, mesh_path(d, c["id"]), c["mode"], str(c["fraction"])] + extra, capture_output=True, text=True, timeout=timeout, env=CASE_ENV)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            if p.returncode != 0 or not got:
                got = [{"verdict": "process failed", "error": re.sub(r"/\S+", "<path>", (p.stderr or "")[-300:])}]
        except subprocess.TimeoutExpired:
            got = [{"verdict": "timeout", "timeout_s": timeout}]
        for r in got[:1]:
            r.update({"case": c["case"], "id": c["id"], "mode": c["mode"], "fraction": c["fraction"], "tris": r.get("tris", c["tris"]), "wall_s": round(time.time() - t0, 1)})
            if "stratum" in c:
                r["stratum"] = c["stratum"]
            if "variant" in c:
                r.update({"variant": c["variant"], "perm": c["perm"]})
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print(c["case"], r["verdict"], r.get("status", ""), f'{r["wall_s"]}s', flush=True)
            print(ROW_PREFIX + json.dumps(r, separators=(",", ":")), flush=True)     # (the row in the job log: a runner that is shut down loses its files, not its log)
            if early_stop and first[key] == c["case"] and r["verdict"] in BROKEN:
                broken_original.add(key)

def cls(r):
    """the failure class: the verdict and the status or the message with its numbers masked"""
    v = r["verdict"]
    msg = r.get("oracle") or r.get("not_clean") or r.get("error") or ""
    msg = re.sub(r"[-+]?\d+(\.\d+)?([eE][-+]?\d+)?", "#", msg)[:90]
    return f"{v} / {r.get('status', '-')} / {msg}" if msg else f"{v} / {r.get('status', '-')}"

def pct(a, q):
    a = sorted(a)
    return a[min(len(a) - 1, int(q * len(a)))] if a else float("nan")

def variant_summary(rs):
    """#2363: the same cases under probe variants and input orders. The metric is the failures over several orders (not one run): per variant the runs,
    the non-ok runs, and per case the non-ok runs over the orders next to every variant (the canary case must be ok everywhere)."""
    vs = sorted({r["variant"] for r in rs})
    print(f"## Probe variants and input orders ({len(rs)} runs)\n")
    print("| variant | runs | ok | not ok | not ok % |")
    print("|---|---|---|---|---|")
    for v in vs:
        x = [r for r in rs if r["variant"] == v]
        bad = sum(r["verdict"] not in OK for r in x)
        print(f"| {v} | {len(x)} | {len(x) - bad} | {bad} | {100 * bad / max(1, len(x)):.1f} |")
    print("\nPer case: not ok runs / runs over the orders (a case that is not ok in some orders only is order dependent).\n")
    print("| id | mode | fraction | " + " | ".join(vs) + " |")
    print("|---|---|---|" + "---|" * len(vs))
    cases = sorted({(r["id"], r["mode"], float(r["fraction"])) for r in rs}, key=lambda t: (int(t[0]), t[1], t[2]))
    for i, m, f in cases:
        cells = []
        for v in vs:
            x = [r for r in rs if r["id"] == i and r["mode"] == m and float(r["fraction"]) == f and r["variant"] == v]
            cells.append(f"{sum(r['verdict'] not in OK for r in x)}/{len(x)}")
        print(f"| {i} | {m} | {f} | " + " | ".join(cells) + " |")
    print("\nStatus text of the not ok runs (counts masked):\n")
    print("| variant | class | runs |")
    print("|---|---|---|")
    for (v, k), n in sorted(Counter((r["variant"], cls(r)) for r in rs if r["verdict"] not in OK).items(), key=lambda t: (t[0][0], -t[1])):
        print(f"| {v} | {k} | {n} |")
    print()

def case_keys(rs):
    return {(r["id"], r["mode"], float(r["fraction"]), r.get("variant", ""), r.get("perm", -1)) for r in rs}

def compare(paths1, paths2):
    """run 1 against run 2 (rows files or job logs). Exit code 2 and no numbers when the case sets differ."""
    r1, r2 = load_rows(paths1), load_rows(paths2)
    k1, k2 = case_keys(r1), case_keys(r2)
    if k1 != k2:
        m1, m2 = {k[0] for k in k1}, {k[0] for k in k2}
        print(f"REFUSED: the case sets differ (run 1: {len(k1)} cases of {len(m1)} models, run 2: {len(k2)} cases of {len(m2)} models; "
              f"cases only in run 1: {len(k1 - k2)}, only in run 2: {len(k2 - k1)}; models in both: {len(m1 & m2)}). Two runs on different cases are not compared.")
        return 2
    broken = BROKEN + (SKIPPED,)
    def per_case(rs):
        d = defaultdict(dict)
        for r in rs:
            d[(r["id"], r["mode"], float(r["fraction"]))][r.get("perm", -1)] = r
        return d
    d1, d2 = per_case(r1), per_case(r2)
    perms = sorted({r.get("perm", -1) for r in r1})
    first = perms[0]
    def klass(r):
        return r["verdict"] if r["verdict"] in OK else ("refused" if r["verdict"] in REFUSED else "wrong" if r["verdict"] in WRONG else "broken")
    for name, d in (("run 1", d1), ("run 2", d2)):
        comp, flipcases, flips = 0, 0, Counter()
        for v in d.values():
            if any(x["verdict"] in broken for x in v.values()):
                continue
            comp += 1
            f = [p for p, x in v.items() if p != first and klass(x) != klass(v[first])]
            flips.update(f)
            flipcases += bool(f)
        print(f"{name}: {len(d)} cases, {comp} comparable, {flipcases} cases with a class flip, flips per order {dict(sorted(flips.items()))}")
    tr = Counter((d1[k][first]["verdict"], d2[k][first]["verdict"]) for k in d1 if d1[k][first]["verdict"] != d2[k][first]["verdict"])
    print("original-order verdict changes (run 1 -> run 2):", dict(tr) if tr else "none")
    return 0

def summary(paths):
    rs = load_rows(paths)
    seen, uniq = set(), []
    for r in rs:
        if r["case"] not in seen:
            seen.add(r["case"]); uniq.append(r)
    rs = uniq
    skipped = [r for r in rs if r["verdict"] == SKIPPED]
    rs = [r for r in rs if r["verdict"] != SKIPPED]
    if skipped:
        print(f"{len(skipped)} rows were skipped by --early-stop (the original frame of their case ended in a timeout or an error): "
              "they are not counted as ok, refused, wrong, broken or as a flip.\n")
    is_variant_row = lambda r: "variant" in r and bool(re.search(r"-(master|B|abs|Babs)-p\d+$", r.get("case", "")))
    vrows = [r for r in rs if is_variant_row(r)]
    rs = [r for r in rs if not is_variant_row(r)]
    if vrows:
        variant_summary(vrows)
        if not rs:
            return 0
    print(f"## MeshMiteredOffset on Thingi10K ({len(rs)} cases, {len({r['id'] for r in rs})} models)\n")
    print("A case is a model, a mode and a distance (a fraction of the bounding box diagonal). `wrong` = Success whose result is not clean or fails the oracle; "
          "`refused` = a status other than Success or Empty (the library says no); `broken` = exception, load failure, timeout. "
          "Rates are over the cases that are not `empty` (an Inward inset that consumed the solid).\n")
    print("| mode | fraction | cases | ok | empty | wrong | refused | broken | wrong % | refused % | broken % | median ms | p95 ms |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    g = defaultdict(list)
    for r in rs:
        g[(r["mode"], float(r["fraction"]))].append(r)
    for (m, f), x in sorted(g.items()):
        c = Counter(r["verdict"] for r in x)
        n = lambda vs: sum(c[v] for v in vs)
        den = max(1, len(x) - c["empty"])
        ms = [r["ms"] for r in x if r.get("ms") is not None]
        print(f"| {m} | {f} | {len(x)} | {c['ok']} | {c['empty']} | {n(WRONG)} | {n(REFUSED)} | {n(BROKEN)} | "
              f"{100 * n(WRONG) / den:.1f} | {100 * n(REFUSED) / den:.1f} | {100 * n(BROKEN) / den:.1f} | {pct(ms, .5):.0f} | {pct(ms, .95):.0f} |")
    print("\n### Census pass-line metrics (#3134; non-refused % incl. broken/wrong, reported, not gated)\n")
    print("| mode | fraction | non-refused % | >= 20 s | max ms | canonical=true | canonical=false | canonical=? |")
    print("|---|---|---|---|---|---|---|---|")
    for (m, f), x in sorted(g.items()):
        c = Counter(r["verdict"] for r in x)
        non_empty = len(x) - c["empty"]
        if non_empty > 0:
            non_ref = non_empty - sum(c[v] for v in REFUSED)
            non_ref_pct = f"{100 * non_ref / non_empty:.1f}"
        else:
            non_ref_pct = "-"
        ms = [r["ms"] for r in x if r.get("ms") is not None]
        slow = sum(1 for r in x if (r.get("ms") or 0) >= 20000 or (r.get("rep_repair_ms") or 0) >= 20000 or r["verdict"] == "timeout")
        ct = sum(1 for r in x if r.get("canonical") is True)
        cf = sum(1 for r in x if r.get("canonical") is False)
        cu = len(x) - ct - cf
        max_ms = f"{max(ms):.0f}" if ms else "0"
        print(f"| {m} | {f} | {non_ref_pct} | {slow} | {max_ms} | {ct} | {cf} | {cu} |")
    spiky = [r for r in rs if r.get("spike")]
    if any("spike" in r for r in rs):
        print(f"\n### Spikes (#3134; not part of the verdict)\n\n{len(spiky)} of {sum('spike' in r for r in rs)} clean results have a vertex that no piece of the offset reaches (`spike`, in units of the distance).\n")
        if spiky:
            print("| id | tris | mode | fraction | spike |")
            print("|---|---|---|---|---|")
            for r in sorted(spiky, key=lambda r: -r["spike"]):
                print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | {r['spike']} |")
    unknown = [r for r in rs if r["verdict"] not in OK + WRONG + REFUSED + BROKEN]
    if unknown:
        print(f"\n{len(unknown)} rows with an unknown verdict: {Counter(r['verdict'] for r in unknown)}")
    bad = [r for r in rs if r["verdict"] not in OK]
    print("\n### Failure classes\n")
    print("| mode | class | cases |")
    print("|---|---|---|")
    for (m, k), n in sorted(Counter((r["mode"], cls(r)) for r in bad).items(), key=lambda t: (t[0][0], -t[1])):
        print(f"| {m} | {k} | {n} |")
    slow_rows = [r for r in rs if (r.get("ms") or 0) >= 20000 or (r.get("rep_repair_ms") or 0) >= 20000 or r["verdict"] == "timeout"]
    if slow_rows:
        print("\n### Cases >= 20 s (CLAUDE.md time rule)\n")
        print("| id | tris | mode | fraction | verdict | ms | rep_repair_ms |")
        print("|---|---|---|---|---|---|---|")
        for r in sorted(slow_rows, key=lambda r: -(r.get("ms") or r.get("rep_repair_ms") or (r.get("timeout_s") or 0) * 1000)):
            ms_cell = "" if r.get("ms") is None else r["ms"]
            rep_cell = "" if r.get("rep_repair_ms") is None else r["rep_repair_ms"]
            print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | {r['verdict']} | {ms_cell} | {rep_cell} |")
    print("\n### Failing cases (one row per case: model id, triangles, mode, fraction, class, ms)\n")
    print("| id | tris | mode | fraction | class | ms |")
    print("|---|---|---|---|---|---|")
    for r in sorted(bad, key=lambda r: (int(r["id"]), r["mode"], float(r["fraction"]))):
        print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | {cls(r)} | {r.get('ms', '')} |")
    return 0

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--count", type=int, default=300); p.add_argument("--max-tris", type=int, default=20000)
    p.add_argument("--min-tris", type=int, default=12); p.add_argument("--fractions", default=FRACTIONS); p.add_argument("--modes", default="Outward,Inward")
    p.add_argument("--ids", default="", help="space separated model ids: exactly these models (count and the size limits are ignored)")
    p.add_argument("--sample-csv", default="", help="CSV with file_id,stratum columns (e.g. demos/PrintPrep/data/sample_500.csv)")
    p.add_argument("--strata", default="", help="comma separated strata filter for --sample-csv")
    p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p.add_argument("--cost-csv", default="", help="CSV id,seconds: pack whole models into the shards by their measured cost instead of round robin")
    p.add_argument("--variants", default="", help="comma list of variant:order, eg master:0,B:0,B:1 (variant master, B, abs or Babs; order 0 is the file's order, N > 0 a seeded permutation of the triangles)")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=300)
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "MeshMiteredOffsetThingi.dll"))
    p.add_argument("--extra", default="", help="extra flags forwarded to the tool (shell-quoted)")
    p.add_argument("--early-stop", action="store_true", help="skip the other variants of a case whose original frame (its first variant) timed out or failed; the rows get the verdict skipped-original-failed")
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    p = sp.add_parser("compare"); p.add_argument("paths", nargs="+"); p.add_argument("--vs", nargs="+", required=True)
    a = ap.parse_args()
    if a.cmd == "plan":
        fr = list(dict.fromkeys(x for x in a.fractions.split(",") if x))
        modes = list(dict.fromkeys(x for x in a.modes.split(",") if x))
        if not fr or any(not 0 < float(x) <= 0.5 for x in fr):
            sys.exit("fractions must be numbers in (0, 0.5]")
        if not modes or any(m not in MODES for m in modes):
            sys.exit("modes must be Outward, Inward and/or DoubleSided")
        if not 0 <= a.shard < a.shards:
            sys.exit("shard must be in [0, shards)")
        ids = a.ids.split()
        if any(not x.isdigit() for x in ids):
            sys.exit("ids must be numbers separated by spaces")
        strata = [x for x in a.strata.split(",") if x]
        variants = []
        for x in [x for x in a.variants.split(",") if x]:
            v, _, o = x.partition(":")
            if v not in ("master", "B", "abs", "Babs") or not o.isdigit() or int(o) > 99:
                sys.exit("variants: comma separated variant:order, variant master, B, abs or Babs, order 0 to 99")
            variants.append((v, int(o)))
        plan(a.out, a.count, a.max_tris, a.min_tris, fr, modes, a.shard, a.shards, ids, variants, a.sample_csv, strata, a.cost_csv)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool, shlex.split(a.extra) if a.extra else (), **({"early_stop": True} if a.early_stop else {}))
    elif a.cmd == "compare": sys.exit(compare(a.paths, a.vs))
    else: sys.exit(summary(a.paths))

if __name__ == "__main__":
    main()
