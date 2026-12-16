#!/usr/bin/env python3
"""
Local real-data 2D benchmark runner over Thingi10K slices, silhouettes, and Clipper2 offsets.
Nothing of the Thingi10K meshes is stored in the repository; meshes are cached outside the repo.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
import subprocess
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
DATA_HELPER_DIR = os.path.join(REPO_ROOT, "benchmarks", "BooleanComparison", "data")
sys.path.insert(0, DATA_HELPER_DIR)

import thingi_pairs as tp  # noqa: E402

PLAN_SEED = 0x2D_2026_12_13


def ensure_outside_repository(path):
    real_p = os.path.realpath(path)
    real_repo = os.path.realpath(REPO_ROOT)
    try:
        common = os.path.commonpath([real_p, real_repo])
    except ValueError:
        common = ""
    if common == real_repo:
        raise SystemExit(
            f"Refusing to store Thingi10K cache inside repository ({real_repo}); "
            "pass a directory outside the workspace (e.g. $HOME/.cache/thingi10k_2d)."
        )


def shuffle_splitmix(items, rng):
    arr = list(items)
    for i in range(len(arr) - 1, 0, -1):
        j = rng.below(i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


def cmd_plan(args):
    clean = tp.read_clean()
    selfint = tp.read_selfint()
    rng = tp.SplitMix64(PLAN_SEED)

    # First 50 large clean models (50k..250k tris) sampled cleanly, disjoint from the 250 normal clean models (<= 100k tris)
    large_pool = [r for r in clean if 50000 <= r[1] <= 250000]
    large_pick = shuffle_splitmix(large_pool, rng)[:50]
    large_ids = {r[0] for r in large_pick}

    normal_pool = [r for r in clean if r[1] <= 100000 and r[0] not in large_ids]
    normal_pick = shuffle_splitmix(normal_pool, rng)[:250]
    clean_ids = {r[0] for r in clean}

    selfint_pool = [r for r in selfint if r[1] <= 100000 and r[0] not in clean_ids]
    selfint_pick = shuffle_splitmix(selfint_pool, rng)[:50]

    # Put the stratified 20-model pilot (14 clean + 3 large + 3 selfint) first so --limit 20 hits all strata
    # and full runs resume directly from row 20 without duplicating pilot work.
    ordered = []
    for k, tris in normal_pick[:14]:
        ordered.append({"id": k, "tris": tris, "stratum": "clean"})
    for k, tris in large_pick[:3]:
        ordered.append({"id": k, "tris": tris, "stratum": "large"})
    for k, tris, si in selfint_pick[:3]:
        ordered.append({"id": k, "tris": tris, "stratum": "selfint", "self_intersections": si})

    for k, tris in normal_pick[14:]:
        ordered.append({"id": k, "tris": tris, "stratum": "clean"})
    for k, tris in large_pick[3:]:
        ordered.append({"id": k, "tris": tris, "stratum": "large"})
    for k, tris, si in selfint_pick[3:]:
        ordered.append({"id": k, "tris": tris, "stratum": "selfint", "self_intersections": si})

    plan = {
        "seed": hex(PLAN_SEED),
        "counts": {"clean": len(normal_pick), "large": len(large_pick), "selfint": len(selfint_pick), "total": len(ordered)},
        "models": ordered,
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(plan, f, indent=2)
    print(f"Wrote plan ({plan['counts']}) to {args.out}")


def find_cached_mesh(meshes_dir, model_id):
    if not os.path.isdir(meshes_dir):
        return None
    prefix = f"{model_id}."
    for name in os.listdir(meshes_dir):
        if name.startswith(prefix) and not name.endswith(".part"):
            return os.path.join(meshes_dir, name)
    return None


def cmd_fetch(args):
    ensure_outside_repository(args.data_dir)
    os.makedirs(args.data_dir, exist_ok=True)
    meshes_dir = os.path.join(args.data_dir, "meshes")
    os.makedirs(meshes_dir, exist_ok=True)

    with open(args.plan) as f:
        models = json.load(f)["models"]
    if args.limit is not None:
        models = models[:args.limit]

    files = tp.file_list(args.data_dir)
    todo = []
    missing_upstream = 0
    for m in models:
        mid = m["id"]
        if find_cached_mesh(meshes_dir, mid) is not None:
            continue
        if mid not in files:
            missing_upstream += 1
            continue
        rel = files[mid]
        dst = os.path.join(meshes_dir, os.path.basename(rel))
        todo.append((mid, f"{tp.BASE}/resolve/main/{rel}", dst))

    print(f"Plan slice={len(models)}, already cached={len(models) - len(todo) - missing_upstream}, to fetch={len(todo)}, not in HF index={missing_upstream}")
    if not todo:
        return

    def _get(item):
        mid, url, dst = item
        tp.fetch_file(url, dst)
        return mid

    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = [ex.submit(_get, item) for item in todo]
        done = 0
        for fut in as_completed(futs):
            fut.result()
            done += 1
            if done % 25 == 0 or done == len(todo):
                print(f"  fetched {done}/{len(todo)}")


def benchmark_dll():
    return os.path.join(HERE, "bin", "Release", "net10.0", "RealData2DBenchmark.dll")


def cmd_run(args):
    ensure_outside_repository(args.data_dir)
    meshes_dir = os.path.join(args.data_dir, "meshes")
    with open(args.plan) as f:
        models = json.load(f)["models"]
    if args.limit is not None:
        models = models[:args.limit]

    # Build Release binary once
    subprocess.run(
        ["dotnet", "build", os.path.join(HERE, "RealData2DBenchmark.csproj"), "-c", "Release", "-f", "net10.0"],
        cwd=REPO_ROOT,
        check=True,
    )
    dll = benchmark_dll()
    if not os.path.exists(dll):
        raise SystemExit(f"Expected built DLL missing: {dll}")

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    completed = set()
    if os.path.exists(args.out):
        with open(args.out) as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    completed.add(json.loads(line)["model_id"])
                except Exception:
                    pass

    pending = [m for m in models if m["id"] not in completed]
    print(f"Target={len(models)}, already completed={len(completed)}, pending={len(pending)}")
    if not pending:
        return

    write_lock = threading.Lock()
    hard_timeout = args.budget + 30

    def _run_one(m):
        mid = m["id"]
        stratum = m["stratum"]
        mpath = find_cached_mesh(meshes_dir, mid)
        if not mpath:
            return json.dumps({
                "model_id": mid,
                "stratum": stratum,
                "load_status": "missing_file",
                "total_cases": 0, "total_ok": 0, "total_empty": 0, "total_refused": 0,
                "total_defect": 0, "total_exception": 0, "total_timeout": 0,
                "over_20s": 0, "pow2_checked": 0, "pow2_failed": 0, "option_c_cases": 0,
                "subcases": {}, "notable_failures": ["missing_cached_file"]
            })
        cmd = ["dotnet", dll, "run", mpath, mid, stratum, str(args.budget)]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=hard_timeout)
            lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip()]
            if proc.returncode == 0 and lines:
                return lines[-1]
            return json.dumps({
                "model_id": mid,
                "stratum": stratum,
                "load_status": f"process_error_{proc.returncode}",
                "total_cases": 0, "total_ok": 0, "total_empty": 0, "total_refused": 0,
                "total_defect": 0, "total_exception": 1, "total_timeout": 0,
                "over_20s": 0, "pow2_checked": 0, "pow2_failed": 0, "option_c_cases": 0,
                "subcases": {}, "notable_failures": [f"proc_exit:{proc.returncode}"]
            })
        except subprocess.TimeoutExpired:
            return json.dumps({
                "model_id": mid,
                "stratum": stratum,
                "load_status": "hard_timeout",
                "timed_out_budget": True,
                "total_cases": 0, "total_ok": 0, "total_empty": 0, "total_refused": 0,
                "total_defect": 0, "total_exception": 0, "total_timeout": 1,
                "over_20s": 1, "pow2_checked": 0, "pow2_failed": 0, "option_c_cases": 0,
                "subcases": {}, "notable_failures": [f"hard_timeout_{hard_timeout}s"]
            })

    with open(args.out, "a") as out_f, ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = [ex.submit(_run_one, m) for m in pending]
        done = 0
        for fut in as_completed(futs):
            row_line = fut.result()
            with write_lock:
                out_f.write(row_line + "\n")
                out_f.flush()
            done += 1
            if done % 10 == 0 or done == len(pending):
                print(f"  ran {done}/{len(pending)} models")


def percentile(sorted_vals, pct):
    if not sorted_vals:
        return 0.0
    k = (len(sorted_vals) - 1) * pct
    lo = int(k)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = k - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def cmd_summary(args):
    rows = []
    with open(args.rows) as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))

    print(f"=== RealData2DBenchmark Summary ({len(rows)} model rows) ===")
    load_counts = {}
    strata_counts = {}
    tot_vtx_slices = 0
    tot_opt_c = 0
    for r in rows:
        ls = r.get("load_status", "unknown")
        load_counts[ls] = load_counts.get(ls, 0) + 1
        st = r.get("stratum", "unknown")
        strata_counts[st] = strata_counts.get(st, 0) + 1
        tot_vtx_slices += r.get("vertex_height_slices", 0)
        tot_opt_c += r.get("option_c_cases", 0)
    print(f"Load statuses: {load_counts}")
    print(f"Strata counts: {strata_counts}, vertex-height slices: {tot_vtx_slices}, Option-C cases (>=16384): {tot_opt_c}")

    agg = {}
    defect_models = {}
    refused_models = {}
    over20_models = {}
    pow2_fail_models = {}

    for r in rows:
        mid = r["model_id"]
        st_name = r.get("stratum", "?")
        for key, sc in r.get("subcases", {}).items():
            a = agg.setdefault(key, {
                "module": sc["module"], "name": sc["name"],
                "cases": 0, "ok": 0, "empty": 0, "refused": 0,
                "defect": 0, "exception": 0, "timeout": 0, "over_20s": 0,
                "pow2_checked": 0, "pow2_failed": 0, "option_c": 0,
                "ms_list": [], "max_ms": 0.0,
                "refused_kinds": {}, "defect_kinds": {}, "exception_types": {}
            })
            a["cases"] += sc["cases"]
            a["ok"] += sc["ok"]
            a["empty"] += sc["empty"]
            a["refused"] += sc["refused"]
            a["defect"] += sc["defect"]
            a["exception"] += sc["exception"]
            a["timeout"] += sc["timeout"]
            a["over_20s"] += sc["over_20s"]
            a["pow2_checked"] += sc["pow2_checked"]
            a["pow2_failed"] += sc["pow2_failed"]
            a["option_c"] += sc.get("option_c_cases", 0)
            if sc["cases"] > 0:
                a["ms_list"].append(sc["total_ms"] / max(1, sc["cases"]))
            a["max_ms"] = max(a["max_ms"], sc["max_ms"])
            for k, v in sc.get("refused_kinds", {}).items():
                a["refused_kinds"][k] = a["refused_kinds"].get(k, 0) + v
                refused_models.setdefault(f"{key}:{k}", []).append((v, mid, st_name))
            for k, v in sc.get("defect_kinds", {}).items():
                a["defect_kinds"][k] = a["defect_kinds"].get(k, 0) + v
                defect_models.setdefault(f"{key}:{k}", []).append((v, mid, st_name))
            for k, v in sc.get("exception_types", {}).items():
                a["exception_types"][k] = a["exception_types"].get(k, 0) + v
            if sc["over_20s"] > 0:
                over20_models.setdefault(key, []).append((sc["max_ms"], mid, st_name))
            if sc["pow2_failed"] > 0:
                pow2_fail_models.setdefault(key, []).append((sc["pow2_failed"], mid, st_name))

    print("\n--- Per-Subcase Table ---")
    hdr = f"{'Subcase':36s} {'Cases':>6s} {'Ok':>6s} {'Empty':>6s} {'Ref':>5s} {'Def':>5s} {'Exc':>5s} {'Tmo':>5s} {'>20s':>5s} {'2^kF':>5s} {'OptC':>5s} {'MedMs':>7s} {'P95Ms':>7s} {'MaxMs':>8s}"
    print(hdr)
    for key in sorted(agg.keys()):
        a = agg[key]
        ms_sorted = sorted(a["ms_list"])
        med = percentile(ms_sorted, 0.50)
        p95 = percentile(ms_sorted, 0.95)
        print(f"{key:36s} {a['cases']:6d} {a['ok']:6d} {a['empty']:6d} {a['refused']:5d} {a['defect']:5d} "
              f"{a['exception']:5d} {a['timeout']:5d} {a['over_20s']:5d} {a['pow2_failed']:5d} {a['option_c']:5d} "
              f"{med:7.1f} {p95:7.1f} {a['max_ms']:8.1f}")
        if a["defect_kinds"]:
            print(f"    defects: {a['defect_kinds']}")
        if a["refused_kinds"]:
            print(f"    refused: {a['refused_kinds']}")
        if a["exception_types"]:
            print(f"    exceptions: {a['exception_types']}")

    if defect_models:
        print("\n--- Top Failing Models by Defect Class ---")
        for dk in sorted(defect_models.keys()):
            top = sorted(defect_models[dk], reverse=True)[:5]
            print(f"  {dk}: {[(mid, st, cnt) for cnt, mid, st in top]}")
    if refused_models:
        print("\n--- Top Models by Refusal Class ---")
        for rk in sorted(refused_models.keys()):
            top = sorted(refused_models[rk], reverse=True)[:5]
            print(f"  {rk}: {[(mid, st, cnt) for cnt, mid, st in top]}")
    if over20_models:
        print("\n--- >20s Tail Models ---")
        for ok in sorted(over20_models.keys()):
            top = sorted(over20_models[ok], reverse=True)[:5]
            print(f"  {ok}: {[(mid, st, f'{ms:.0f}ms') for ms, mid, st in top]}")
    if pow2_fail_models:
        print("\n--- 2^k Scale Identity Failures ---")
        for pk in sorted(pow2_fail_models.keys()):
            top = sorted(pow2_fail_models[pk], reverse=True)[:5]
            print(f"  {pk}: {[(mid, st, cnt) for cnt, mid, st in top]}")


def main():
    p = argparse.ArgumentParser(description="RealData2DBenchmark Thingi10K runner")
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("plan")
    sp.add_argument("--out", required=True)
    sp.set_defaults(func=cmd_plan)

    sf = sub.add_parser("fetch")
    sf.add_argument("--plan", required=True)
    sf.add_argument("--data-dir", required=True)
    sf.add_argument("--limit", type=int, default=None)
    sf.add_argument("--jobs", type=int, default=4)
    sf.set_defaults(func=cmd_fetch)

    sr = sub.add_parser("run")
    sr.add_argument("--plan", required=True)
    sr.add_argument("--data-dir", required=True)
    sr.add_argument("--out", required=True)
    sr.add_argument("--limit", type=int, default=None)
    sr.add_argument("--jobs", type=int, default=4)
    sr.add_argument("--budget", type=int, default=120)
    sr.set_defaults(func=cmd_run)

    ss = sub.add_parser("summary")
    ss.add_argument("--rows", required=True)
    ss.set_defaults(func=cmd_summary)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
