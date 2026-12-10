# The certifying checker on Thingi10K (docs/research/CERTIFICATE_HARDENING_2026-11.md): the driver of
# `BooleanComparison certify thingi` (CertifyThingi.cs). Nothing of the data is part of this repository; the models are
# fetched at run time, and the output holds result rows only (ids, sizes, verdicts, clauses, times), never a mesh.
#
#   python3 data/certify_thingi.py plan <cases.jsonl> [--self N] [--pairs N] [--contact N] [--max-tris T]
#           the cases: self-unions of the first N models of clean_models.csv in a SplitMix64 order (seed 20261125), the
#           first N pairs of pairs.csv and N per variant of contact_pairs.csv; only models with at most T triangles
#           --variants v1,v2 only these contact variants; --only-case name1,name2 only these cases (an unknown name is an error)
#           --rounding N[@OFFSET]: the comparison with Valque and Lazard 2025 (rounding-thingi, RoundingThingi.cs): N models of
#           selfint_models.csv (the 4524 self-intersecting ones) in a SplitMix64 order (seed 20261208) under T triangles, from position
#           OFFSET of that order (default 0; shards of one sample: 1500@0, 1500@1500, ...), each twice, MeshRobustRepair with
#           SafeRounding off (case round-<id>-off) and on (round-<id>-on). The run prints each of their rows into the log as
#           "row| <json>"; summary reads such lines from a saved job log too, so the logs of several shards merge into one summary
#   python3 data/certify_thingi.py fetch <dir> <cases.jsonl>     the models of the cases -> <dir>/meshes (huggingface)
#   python3 data/certify_thingi.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool BooleanComparison.dll]
#           one process per case (all three operations), a timeout per case; resumes (cases in out.jsonl are skipped)
#           --extra 'ops=union clauses split=5': arguments of the tool added to every case (default none: the three operations at the default depth)
#   python3 data/certify_thingi.py summary <out.jsonl>...        the counts by verdict and clause, the cost against the size
#   run ... --command region-compare   the gate of E' stage 4 (#1630): each operation with and without RegionClipping (RegionClippingCompare.cs); summary then
#           counts "same" and the differences and gives the time with and without (python3 data/certify_thingi.py summary --region <out.jsonl>...)
import argparse, csv, json, math, os, re, subprocess, sys, time, statistics as st
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # (also under python3 -I)
import thingi_pairs as tp
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
LISTS = os.path.join(os.path.dirname(HERE), "thingi-pairs")
SEED = 20261125
SEED_ROUNDING = 20261208          # (the day of the owner's approval of the comparison)
ROUNDING_MODES = ("off", "on")
OPS = ["union", "intersection", "difference"]

def rows(name):
    with open(os.path.join(LISTS, name)) as f:
        return list(csv.DictReader(l for l in f if not l.startswith("#")))

def seeded(ids, seed):
    """ids in a SplitMix64 Fisher-Yates order of their ascending order (a prefix does not depend on how many are taken)"""
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def rounding_slice(s):
    """--rounding: "N" or "N@OFFSET" -> (N, OFFSET)"""
    n, _, off = str(s).partition("@")
    n, off = int(n), int(off or 0)
    if n < 0 or off < 0:
        raise ValueError(f"--rounding {s}: count and offset must not be negative")
    return n, off

def plan(out, n_self, n_pairs, n_contact, max_tris, variants=None, only=None, n_rounding=0, rounding_offset=0):
    tris = {k: n for k, n in tp.read_clean()}
    ok = lambda *ids: all(tris.get(i, 1 << 62) <= max_tris for i in ids)
    cases = []
    pool = seeded([k for k in tris if ok(k)], SEED)
    for k in pool[:n_self]:
        cases.append({"case": f"self-{k}", "args": ["self", k], "ids": [k]})
    for r in [r for r in rows("pairs.csv") if ok(r["a"], r["b"])][:n_pairs]:
        cases.append({"case": f"pair-{r['pair']}", "args": ["pair", r["a"], r["b"]] + [r[x] for x in ("qx", "qy", "qz", "qw", "tx", "ty", "tz")], "ids": [r["a"], r["b"]]})
    contact = rows("contact_pairs.csv")
    for v in sorted({r["variant"] for r in contact}):
        if variants and v not in variants:        # (--variants: only these contact variants)
            continue
        for r in [r for r in contact if r["variant"] == v and ok(r["a"], r["b"])][:n_contact]:
            cases.append({"case": f"contact-{r['pair']}-{v}", "args": ["contact", r["a"], r["b"], v, r["axis"], r["sign"], r["param"]], "ids": [r["a"], r["b"]]})
    if n_rounding > 0:
        si = {k: n for k, n, _ in tp.read_selfint()}
        for k in seeded([k for k, n in si.items() if n <= max_tris], SEED_ROUNDING)[rounding_offset:rounding_offset + n_rounding]:
            for m in ROUNDING_MODES:
                cases.append({"case": f"round-{k}-{m}", "args": ["rounding", k, m], "ids": [k], "tris": si[k]})
    # the defect clusters the rounding leaves at its budget (BooleanComparison defect-clusters, the lever comparison of #1630 / #1047):
    # no count of their own, only by name in --only-case, clusters-<id>-<op> or clusters-<id>-<op>-<budget> (the model and its rotated,
    # shifted copy, as export; the operation union, intersection or difference; the pair-test budget, default the boolean's)
    for n in only or ():
        c = clusters_case(n) or census_case(n)
        if c:
            cases.append(c)
    if only:                                 # (--only-case: just these cases, eg contact-0001-mirror; a name that matches none is an error, not an empty plan)
        missing = [n for n in only if n not in {c["case"] for c in cases}]
        if missing:
            sys.exit(f"plan: no such case {missing} among {[c['case'] for c in cases]}")
        cases = [c for c in cases if c["case"] in only]
    with open(out, "w") as f:
        f.write("".join(json.dumps(c) + "\n" for c in cases))
    print(len(cases), "cases,", len({i for c in cases for i in c["ids"]}), "models, at most", max_tris, "triangles per model")

CLUSTER_OPS = ("union", "intersection", "difference")

def clusters_case(name):
    """the case of a name clusters-<id>-<op>[-<budget>], None for any other name; a malformed clusters name is an error"""
    if not name.startswith("clusters-"):
        return None
    parts = name.split("-")[1:]
    if len(parts) not in (2, 3) or not parts[0].isdigit() or parts[1] not in CLUSTER_OPS or (len(parts) == 3 and not parts[2].isdigit()):
        raise ValueError(f"plan: {name} is not clusters-<id>-<union|intersection|difference>[-<budget>]")
    return {"case": name, "args": ["clusters"] + parts, "ids": [parts[0]]}

def census_case(name):
    """the case of a name census-<id> (defect-clusters repair:<mesh>: the census of Brief 5 at each resolve rounding's stop, #2427), None for any other name"""
    if not name.startswith("census-"):
        return None
    parts = name[len("census-"):].split("-")
    if len(parts) not in (1, 2) or not all(x.isdigit() for x in parts):
        raise ValueError(f"plan: {name} is not census-<id>[-<budget factor>]")
    return {"case": name, "args": ["census"] + parts, "ids": [parts[0]]}

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))     # the repository root

def outside_repository(d):
    """the download directory must not be inside the repository: models are not committed (CLAUDE.md, no mesh files)"""
    d, r = os.path.realpath(d), os.path.realpath(ROOT)
    return os.path.commonpath([d, r]) != r

def fetch(d, cases):
    if outside_repository(d) == False:
        sys.exit(f"fetch: {d} is inside the repository {ROOT}; use a directory outside it (models are never committed)")
    os.makedirs(d, exist_ok=True)
    files = tp.file_list(d)
    ids = sorted({i for c in load_cases(cases) for i in c["ids"]}, key=int)
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k]))), ids))
    print(len(ids), "models fetched")

def load_cases(p):
    with open(p) as f:
        return [json.loads(l) for l in f if l.strip()]

def mesh_path(d, k):
    m = os.path.join(d, "meshes")
    for n in os.listdir(m):
        if n.split(".")[0] == k:
            return os.path.join(m, n)
    raise FileNotFoundError(k)

STDERR_LINES = 20

def stderr_tail(text):
    """the last STDERR_LINES lines of a process's stderr (bytes or str or None)"""
    if text is None: return ""
    if isinstance(text, bytes): text = text.decode("utf-8", "replace")
    return "\n".join(text.splitlines()[-STDERR_LINES:])

def run(cases, d, out, timeout, tool, command="certify", extra=()):
    done = set()
    if os.path.exists(out):
        for r in load_rows([out]):
            done.add(r["case"])
    for c in load_cases(cases):
        if c["case"] in done:
            continue
        args = list(c["args"])
        n_ids = 1 if args[0] in ("self", "rounding", "clusters", "census") else 2
        for i in range(1, 1 + n_ids):
            args[i] = mesh_path(d, args[i])
        t0 = time.time()
        try:
            if args[0] == "rounding":        # (rounding-thingi <mesh> off|on [extra]: ignore certify-only extras)
                cmd = ["dotnet", tool, "rounding-thingi"] + args[1:] + [x for x in extra if x in ("localized-replay", "refine-proto", "keep-local", "keep-local-k1", "k1")]
            elif args[0] == "clusters":      # (defect-clusters rotated:<mesh> <op> [budget]: one row, no extra arguments)
                cmd = ["dotnet", tool, "defect-clusters", "rotated:" + args[1]] + args[2:]
            elif args[0] == "census":        # (defect-clusters repair:<mesh>: one row with a census per resolve round)
                cmd = ["dotnet", tool, "defect-clusters", "repair:" + args[1]] + args[2:]
            else:
                cmd = ["dotnet", tool] + (["region-compare", "thingi"] if command == "region-compare" else ["certify", "thingi"]) + args + list(extra)
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
            lines = [l for l in p.stdout.splitlines() if l.startswith("{")]
            got = [json.loads(l) for l in lines]
            tail = stderr_tail(p.stderr)
            if p.returncode != 0 or not got:
                got.append({"verdict": "process failed", "message": (p.stderr or "")[-300:]})
        except subprocess.TimeoutExpired as e:
            got = [json.loads(l) for l in (e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or "")).splitlines() if l.startswith("{")]
            got.append({"verdict": "timeout", "timeout_s": timeout})
            tail = stderr_tail(e.stderr)
        with open(out, "a") as f:
            for r in got:
                r["case"] = c["case"]
                r["wall_s"] = round(time.time() - t0, 1)
                if r["verdict"] not in OK_VERDICTS + ROUNDING_OK + CLUSTERS_OK and tail:
                    r["stderr_tail"] = tail          # (the last lines of the process's stderr, for a failing row)
                f.write(json.dumps(r) + "\n")
        print(c["case"], " ".join(f"{r.get('op', '-')}:{r['verdict']}" for r in got), flush=True)
        if args[0] in ("rounding", "clusters", "census"):     # (the whole row in the log, one line: the artifact is not readable everywhere; summary reads these lines back)
            for r in got:
                print(ROW_PREFIX + json.dumps(r, separators=(",", ":")), flush=True)
        for r in got:
            if r["verdict"] not in OK_VERDICTS + ROUNDING_OK + CLUSTERS_OK:
                print(f"    {r.get('op', '-')} {r['verdict']}: {r.get('message', '')[:300]}" + (f" [exact {r['exact']}]" if "exact" in r else "")
                      + (f" [uncovered {r['uncovered']}, pieces {r['pieces']}, checker {r['t_check_ms']} ms]" if "uncovered" in r and "pieces" in r and "t_check_ms" in r else ""), flush=True)
                for l in r.get("stderr_tail", "").splitlines():
                    print("      stderr| " + l, flush=True)
                for t in r.get("uncovered_triangles", []):        # (extra argument dump-uncovered, #1712: one line per triangle, compact JSON)
                    print("      uncovered| " + json.dumps(t, separators=(",", ":")), flush=True)
    # the gate of the region comparison: any row that is not "same" (a difference, a timeout, an error) makes the run, and so the job, fail
    if command == "region-compare":
        bad = [r for r in load_rows([out]) if r["verdict"] not in OK_VERDICTS]
        if bad:
            print(len(bad), "rows are not 'same'", file=sys.stderr)
            return 1
    return 0

ROW_PREFIX = "row| "

def load_rows(paths):
    """the rows of rows.jsonl files, and of job logs: the lines with "row| <json>" (after any prefix such as a timestamp)"""
    out = []
    for p in paths:
        with open(p) as f:
            for l in f:
                i = l.find(ROW_PREFIX)
                try:
                    out.append(json.loads(l[i + len(ROW_PREFIX):] if i >= 0 else l))
                except ValueError:
                    pass
    return out

def summary(paths):
    rs = load_rows(paths)
    is_census = lambda r: r.get("case", "").startswith("census-")
    census = [r for r in rs if is_census(r)]
    if census:
        summary_census(census)
        rs = [r for r in rs if not is_census(r)]
    is_clusters = lambda r: r.get("case", "").startswith("clusters-")
    clusters = [r for r in rs if is_clusters(r)]
    if clusters:
        summary_clusters(clusters)
        rs = [r for r in rs if not is_clusters(r)]
        if not rs:
            return
        print()
    is_round = lambda r: r.get("case", "").startswith("round-")
    rounding = [r for r in rs if is_round(r)]
    if rounding:
        summary_rounding(rounding)
        rs = [r for r in rs if not is_round(r)]
        if not rs:
            return
        print()
    cls = lambda r: r["case"].split("-")[0] + ("-" + r["case"].split("-", 2)[2] if r["case"].startswith("contact") else "")
    classes = sorted({cls(r) for r in rs})
    verdicts = ["certified", "uncovered", "removed parts", "rejected", "not applicable", "boolean failed", "boolean exception", "checker exception", "error", "timeout", "process failed"]
    print("| class | operations | " + " | ".join(verdicts) + " |")
    print("|---|---:|" + "---:|" * len(verdicts))
    for c in classes + ["all"]:
        sel = [r for r in rs if c == "all" or cls(r) == c]
        print(f"| {c} | {len(sel)} | " + " | ".join(str(sum(1 for r in sel if r['verdict'] == v)) for v in verdicts) + " |")
    rej = [r for r in rs if r["verdict"] in ("rejected", "uncovered", "boolean failed", "boolean exception", "checker exception", "timeout", "process failed")]
    if rej:
        print("\nnot certified (case, op, verdict, clause, message):\n")
        for r in rej:
            print(f"- {r['case']} {r.get('op', '-')} {r['verdict']} {r.get('clause', '')}: {r.get('message', '')[:200]}")
    tim = [r for r in rs if "t_check_ms" in r and "trisA" in r]
    if tim:
        print("\n| input triangles (A + B) | operations | boolean ms median | checker ms median | checker ms max | checker / boolean median |")
        print("|---|---:|---:|---:|---:|---:|")
        for lo, hi in ((0, 5000), (5000, 10000), (10000, 20000), (20000, 40000), (40000, 1 << 40)):
            sel = [r for r in tim if lo <= r["trisA"] + r["trisB"] < hi]
            if sel:
                print(f"| {lo}-{hi if hi < 1 << 40 else ''} | {len(sel)} | {st.median(r['t_bool_ms'] for r in sel):.0f} | {st.median(r['t_check_ms'] for r in sel):.0f} | "
                      f"{max(r['t_check_ms'] for r in sel):.0f} | {st.median(r['t_check_ms'] / max(r['t_bool_ms'], 1e-3) for r in sel):.1f} |")

CLUSTERS_OK = ("measured",)                         # (a row of defect-clusters: the boolean ran and its defects were counted)
ROUNDING_OK = ("clean", "not clean", "failed")   # (rows of rounding-thingi that need no stderr tail: the verdicts of a finished repair)
ROUNDING_VERDICTS = ["clean", "not clean", "failed", "exception", "error", "timeout", "process failed"]

def pct(x, q):
    """the q quantile by nearest rank, the median (q = 0.5) the usual one; NaN values left out, NaN for none"""
    x = sorted(v for v in x if not math.isnan(v))
    if not x:
        return float("nan")
    return st.median(x) if q == 0.5 else x[min(len(x) - 1, int(q * len(x)))]

def summary_census(rs):
    """the census of Brief 5 (#2427): per model and resolve round the stop, the defects, the clusters with intersections, the qualifying ones and the giant share"""
    rs = list({r["case"]: r for r in rs}.values())
    print("**Census at the resolve rounding's stop** (qualifying: closed, an intersecting pair, patch <= 16384 triangles and <= 0.35 of the mesh, "
          "p10 headroom >= 0.25 of the limit)\n")
    print("| case | verdict | round | stopped | intersections / degenerate left | closed | clusters (with pairs) | qualifying (defect headroom) | giant share |")
    print("|---|---|---:|---|---|---|---|---:|---:|")
    for r in sorted(rs, key=lambda r: r["case"]):
        if r.get("verdict") != "measured":
            print(f"| {r['case']} | {r.get('verdict')}: {r.get('message', '')[:100]} | | | | | | | |")
            continue
        for i, q in enumerate(r.get("resolve_rounds", [])):
            print(f"| {r['case']} | measured | {i} | {q.get('stopped')} | {q.get('remaining_intersections'):,} / {q.get('remaining_degenerate'):,} | "
                  f"{q.get('census_closed')} | {q.get('census_clusters'):,} ({q.get('census_clusters_with_pairs'):,}) | {q.get('census_qualifying_clusters')} ({q.get('census_qualifying_clusters_defect_headroom')}) | "
                  f"{q.get('census_giant_defect_share', 0):.2f} |")
    print()

def summary_clusters(rs):
    """the defect clusters at the rounding's stop: per case the stop, the defects left and the histogram of the clusters' vertex counts"""
    rs = list({r["case"]: r for r in rs}.values())
    print("**The defects the rounding leaves, as clusters** (defect-clusters: intersecting pairs and degenerate triangles of the result; "
          "a cluster is the defect triangles joined by an intersection or a common vertex)\n")
    print("| case | verdict | stopped | evaluations | pair tests counted / exact | defects left (intersections / degenerate) | clusters "
          "| clusters by vertices (<=3, <=5, <=10, <=15, <=20, <=50, <=100, <=1000, more) | vertices median / p90 / max | rounding ms |")
    print("|---|---|---|---:|---|---|---:|---|---|---:|")
    for r in sorted(rs, key=lambda r: r["case"]):
        if r.get("verdict") != "measured":
            print(f"| {r['case']} | {r.get('verdict')}: {r.get('message', '')[:100]} | | | | | | | | |")
            continue
        bins = " / ".join(str(b["clusters"]) for b in r.get("bins", []))
        sizes = f"{r.get('cluster_vertices_median', '-')} / {r.get('cluster_vertices_p90', '-')} / {r.get('cluster_vertices_max', '-')}"
        print(f"| {r['case']} | measured | {r['stopped']} | {r['evaluations']:,} | {r['pair_tests']:,} / {r['exact_tests']:,} | "
              f"{r['remaining_intersections']:,} / {r['remaining_degenerate']:,} | {r['clusters']:,} | {bins} | {sizes} | {r['rounding_ms']:,} |")
    # (the bound of lever 4a: the exact tests of the evaluations rejected on the count, against the fewest that reach that exit)
    rej = [r for r in rs if r.get("verdict") == "measured" and "count_rejections" in r]
    if rej:
        print("\n| case | rejections on the count | their new-side exact tests | fewest (oldI + 1) | saving bound, share of the exact tests "
              "| made / fewest (<2, <4, <8, <16, <64, more) |\n|---|---:|---:|---:|---:|---|")
        for r in sorted(rej, key=lambda r: r["case"]):
            share = (r["count_rejection_tests"] - r["count_rejection_fewest"]) / r["exact_tests"] if r["exact_tests"] else 0
            print(f"| {r['case']} | {r['count_rejections']:,} | {r['count_rejection_tests']:,} | {r['count_rejection_fewest']:,} | {100 * share:.1f} % "
                  f"| {' / '.join(str(x) for x in r.get('count_rejection_ratios', []))} |")

def summary_rounding(rs):
    """the comparison with Valque and Lazard 2025: per mode the verdicts, the result's stage, the defects the rounding left, the drift,
    the triangles removed and the times; then the models by their pair of verdicts (off, on)"""
    mode = lambda r: r["case"].rsplit("-", 1)[1]
    model = lambda r: r["case"].split("-")[1]
    first = {}
    for r in rs:                     # (a run with several extra-argument sets runs the rounding cases once per set: the first row counts)
        first.setdefault(r["case"], r)
    rs = list(first.values())
    print("**MeshRobustRepair on self-intersecting Thingi10K models, SafeRounding off and on** (rounding-thingi; verdict: NotCleanReason of the result with the self-intersection check)\n")
    print("| SafeRounding | models | " + " | ".join(ROUNDING_VERDICTS) + " |")
    print("|---|---:|" + "---:|" * len(ROUNDING_VERDICTS))
    for m in ROUNDING_MODES:
        sel = [r for r in rs if mode(r) == m]
        print(f"| {m} | {len(sel)} | " + " | ".join(str(sum(1 for r in sel if r["verdict"] == v)) for v in ROUNDING_VERDICTS) + " |")
    print("\nThe rounding columns count the models whose result is the exact resolve's (the rounding of a stage whose result was not used says"
          " nothing); the drift is the larger of the two rounding passes of the last round (the resolve's and the one after the separation),"
          " in the input's units over its diagonal: a lower bound of the total movement, which is at most their sum.\n")
    print("| SafeRounding | result from | not clean, by reason | rounding clean (last round) | rounding left defects | largest pass drift / diagonal max | p99 | triangles removed (models, sum) | total ms median | p95 | max | exact resolve ms median | p95 |")
    print("|---|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|")
    for m in ROUNDING_MODES:
        sel = [r for r in rs if mode(r) == m]
        paths, reasons = {}, {}
        for r in sel:
            if "path" in r: paths[r["path"]] = paths.get(r["path"], 0) + 1
            if r["verdict"] == "not clean": reasons[r["not_clean"]] = reasons.get(r["not_clean"], 0) + 1
        exact = [r for r in sel if r.get("path") == "ExactResolve"]
        last = [(r.get("separated_clean", r.get("resolve_clean")), r) for r in exact if "resolve_clean" in r or "separated_clean" in r]
        left = sum(1 for c, _ in last if c is False)
        drift = [max(float(r.get("resolve_drift_rel", 0)), float(r.get("separated_drift_rel", 0))) for r in exact if "resolve_drift_rel" in r or "separated_drift_rel" in r]
        removed = [r.get("resolve_removed_tris", 0) + r.get("separated_removed_tris", 0) for r in exact]
        tot = [r["total_ms"] for r in sel if "total_ms" in r and r["verdict"] in ROUNDING_OK]
        ex = [r["ms_exact_resolve"] for r in sel if "ms_exact_resolve" in r]
        print(f"| {m} | {', '.join(f'{k} {v}' for k, v in sorted(paths.items())) or '-'} | {', '.join(f'{k} {v}' for k, v in sorted(reasons.items())) or '-'} | "
              f"{sum(1 for c, _ in last if c)} of {len(last)} | {left} | {pct(drift, 1.0):.3g} | {pct(drift, 0.99):.3g} | "
              f"{sum(1 for x in removed if x > 0)}, {sum(removed)} | {pct(tot, 0.5):.0f} | {pct(tot, 0.95):.0f} | {max(tot, default=float('nan')):.0f} | {pct(ex, 0.5):.0f} | {pct(ex, 0.95):.0f} |")
    both = {}
    for r in rs:
        both.setdefault(model(r), {})[mode(r)] = r
    pairs = {}
    for k, d in both.items():
        key = (d.get("off", {}).get("verdict", "missing"), d.get("on", {}).get("verdict", "missing"))
        pairs[key] = pairs.get(key, 0) + 1
    print("\n| verdict off | verdict on | models |")
    print("|---|---|---:|")
    for (a, b), n in sorted(pairs.items(), key=lambda x: -x[1]):
        print(f"| {a} | {b} | {n} |")
    dt = [(d["on"]["ms_exact_resolve"] - d["off"]["ms_exact_resolve"], k) for k, d in both.items()
          if "ms_exact_resolve" in d.get("on", {}) and "ms_exact_resolve" in d.get("off", {})]
    if dt:
        print(f"\nexact resolve, on less off (the cost of the rounding and of the rounds it saves), over {len(dt)} models: median {pct([x for x, _ in dt], 0.5):.0f} ms, "
              f"p95 {pct([x for x, _ in dt], 0.95):.0f} ms, max {max(dt)[0]:.0f} ms ({max(dt)[1]})")
    worse = sorted(k for k, d in both.items() if d.get("off", {}).get("verdict") == "clean" and d.get("on", {}).get("verdict") != "clean")
    bad = [r for r in rs if r["verdict"] not in ("clean",)]
    if worse:
        print("\nclean with SafeRounding off, not with it on: " + ", ".join(worse))
    failed = [r for r in rs if r["verdict"] == "failed"]
    if failed:
        # (Apply() false: the stage of the result and the head of its ResultReason, the part before the first ';' or ':')
        by = Counter((r.get("path", "-"), mode(r), head(r.get("reason", ""))) for r in failed)
        print("\n| Apply() false: result from | reason | off | on |\n|---|---|---:|---:|")
        for path, reason in sorted({(p, q) for p, _, q in by}, key=lambda k: (-sum(by[(k[0], m, k[1])] for m in ROUNDING_MODES), k)):
            print(f"| {path} | {reason} | {by[(path, 'off', reason)]} | {by[(path, 'on', reason)]} |")
    slow = sorted((r for r in rs if isinstance(r.get("total_ms"), (int, float)) and r["total_ms"] > SLOW_MS), key=lambda r: -r["total_ms"])
    if slow:
        print(f"\nabove {SLOW_MS // 1000} s (the rule's limit for one input), off {sum(mode(r) == 'off' for r in slow)}, on {sum(mode(r) == 'on' for r in slow)}; "
              "the slowest (case, ms, triangles, stage, the largest phase):\n")
        for r in slow[:SLOW_LIST]:
            ph = phases(r)
            top = max(ph, key=ph.get) if ph else "-"
            print(f"- {r['case']} {r['total_ms']:.0f} ms, {r.get('tris_in', '?')} triangles, {r.get('path', '-')}, {top} {ph.get(top, 0):.0f} ms")
    if bad:
        print("\nnot clean (case, verdict, stage: reason; the result's NotCleanReason; the exact resolve's reason):\n")
        for r in sorted(bad, key=lambda r: r["case"]):
            print(f"- {r['case']} {r['verdict']} [{r.get('path', '-')}]: {(r.get('reason') or r.get('message', ''))[:200]}; "
                  f"result: {r.get('not_clean', '') or '-'}; exact resolve: {r.get('exact_reason', '')[:200] or '-'}")

SLOW_MS = 20000
TOP_DOTTED = ("solidify_check", "solidify_finish")     # (the wrap.* phases are top-level by the rule of phases())
SLOW_LIST = 25

def head(reason):
    """the head of a reason: the part before the first ';' or ':' (the detail after it names the parts or the numbers)"""
    return (re.split(r"[;:]", reason, maxsplit=1)[0].strip() or "(empty)") if reason else "(empty)"

def phases(r):
    """the top-level phases of a row (ms_<phase>) and the time no phase covers. MeshRobustRepair's end_phase restarts one timer, so
    every name it records is top-level, the dotted ones too (solidify.check, solidify.finish, wrap.fill, wrap.features,
    wrap.simplify, wrap.target, wrap.quality); the sub-phases are the exact path's (exact.*, timed apart inside exact) and the
    solidify's own (solidify.<name> from MeshWindingNumberSolidify, inside solidify)"""
    top = {k[3:]: v for k, v in r.items() if k.startswith("ms_") and isinstance(v, (int, float))
           and (k[3:] in TOP_DOTTED or not k.startswith(("ms_exact_", "ms_solidify_")))}
    if isinstance(r.get("total_ms"), (int, float)):
        top["other"] = max(0, r["total_ms"] - sum(top.values()))
    return top

OK_VERDICTS = ("same", "not compared (not clean)")     # (the second is counted apart: the results are not clean, so their surfaces are not compared)

def summary_region(paths):
    rs = load_rows(paths)
    verdicts = ["same", "not compared (not clean)", "failed differently", "status differs", "reason differs", "surface differs", "difference failed", "certificate rejected", "certificate run failed",
                "certificate exception", "exception off", "exception on", "error", "timeout", "process failed"]
    cls = lambda r: r["case"].split("-")[0] + ("-" + r["case"].split("-", 2)[2] if r["case"].startswith("contact") else "")
    print("| class | operations | " + " | ".join(verdicts) + " |")
    print("|---|---:|" + "---:|" * len(verdicts))
    for c in sorted({cls(r) for r in rs}) + ["all"]:
        sel = [r for r in rs if c == "all" or cls(r) == c]
        print(f"| {c} | {len(sel)} | " + " | ".join(str(sum(1 for r in sel if r["verdict"] == v)) for v in verdicts) + " |")
    snapped = {r["case"] for r in rs if "snapped" in r}
    if snapped:
        print(f"\ncontact cases placed after a snap of both meshes to 2^-46 (no exact placement before; the planar faces keep their contact): {len(snapped)}")
    certs = {}
    for r in rs:
        if "cert" in r: certs[r["cert"]] = certs.get(r["cert"], 0) + 1
    print("\ncertificate on the result with the switch on (a third run): " + (", ".join(f"{k} {v}" for k, v in sorted(certs.items())) or "none"))
    bad = [r for r in rs if r["verdict"] not in OK_VERDICTS]
    ex = {}
    for r in bad:
        if "exact" in r: ex[r["exact"]] = ex.get(r["exact"], 0) + 1
    if bad:
        print("\nexact column of the differing rows (the two unrounded results, informational; the verdict is that of the rounded results): " + (", ".join(f"{k} {v}" for k, v in sorted(ex.items())) or "none"))
    if bad:
        print("\ndifferences (case, op, verdict, message):\n")
        for r in bad:
            print(f"- {r['case']} {r.get('op', '-')} {r['verdict']}: {r.get('message', '')[:300]}" + (f" [exact {r['exact']}, {r.get('exact_tris', '')}; min edge {r['min_edge']:.3g}, rounding resolution {r['round_res']:.3g}, repair tolerance {r.get('repair_tol', 0):.3g}]" if "exact" in r and "min_edge" in r else (f" [exact {r['exact']}]" if "exact" in r else "")))
            for l in r.get("stderr_tail", "").splitlines():
                print("    stderr| " + l)
    tim = [r for r in rs if "t_off_ms" in r and "t_on_ms" in r]
    if tim:
        print(f"\ntime over {len(tim)} operations: without {sum(r['t_off_ms'] for r in tim) / 1000:.1f} s, with {sum(r['t_on_ms'] for r in tim) / 1000:.1f} s")
        print("\n| input triangles | operations | median ms without | median ms with | max ms without | max ms with | slowest with / without |")
        print("|---|---:|---:|---:|---:|---:|---:|")
        for lo, hi in ((0, 5000), (5000, 20000), (20000, 100000), (100000, 1 << 40)):
            sel = [r for r in tim if lo <= r.get("tris", r.get("trisA", 0) + r.get("trisB", 0)) < hi]
            if sel:
                print(f"| {lo}-{hi if hi < 1 << 40 else ''} | {len(sel)} | {st.median(r['t_off_ms'] for r in sel):.0f} | {st.median(r['t_on_ms'] for r in sel):.0f} | "
                      f"{max(r['t_off_ms'] for r in sel):.0f} | {max(r['t_on_ms'] for r in sel):.0f} | {max(r['t_on_ms'] / max(r['t_off_ms'], 1e-3) for r in sel):.1f} |")
    return 1 if bad or not rs else 0        # a timeout, an error or a difference makes the job red

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--self", type=int, default=20); p.add_argument("--pairs", type=int, default=20)
    p.add_argument("--contact", type=int, default=3); p.add_argument("--max-tris", type=int, default=20000)
    p.add_argument("--variants", default="", help="comma list: only these contact variants (default all)")
    p.add_argument("--only-case", default="", help="comma list of case names, eg contact-0001-mirror: only these cases (default all)")
    p.add_argument("--rounding", default="0", help="N or N@OFFSET: self-intersecting models of selfint_models.csv from position OFFSET of the seeded order, SafeRounding off and on (default 0: none)")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=600); p.add_argument("--command", choices=["certify", "region-compare"], default="certify")
    p.add_argument("--extra", default="", help="extra arguments of the tool for every case, one string split at spaces, eg 'ops=union clauses split=5' (default none)")
    p.add_argument("--tool", default=os.path.join(os.path.dirname(HERE), "bin", "Release", "net10.0", "BooleanComparison.dll"))
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+"); p.add_argument("--region", action="store_true")
    a = ap.parse_args()
    if a.cmd == "plan": plan(a.out, a.self, a.pairs, a.contact, a.max_tris, [v for v in a.variants.split(',') if v], [c for c in a.only_case.split(',') if c], *rounding_slice(a.rounding))
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": sys.exit(run(a.cases, a.dir, a.out, a.timeout, a.tool, a.command, a.extra.split()))
    elif a.region: sys.exit(summary_region(a.paths))
    else: summary(a.paths)

if __name__ == "__main__":
    main()
