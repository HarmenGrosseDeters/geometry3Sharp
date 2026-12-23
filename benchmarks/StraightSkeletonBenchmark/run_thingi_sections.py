#!/usr/bin/env python3
"""
Local real-outline benchmark for StraightSkeleton2d and PolygonRoofGenerator on
plane sections of Thingi10K models, verified by StraightSkeletonJudge.

Thingi10K mesh files are ALWAYS cached outside the repository (e.g. /tmp/thingi10k_ss).
Never commit mesh files.
"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
DATA_HELPER_DIR = os.path.join(REPO_ROOT, "benchmarks", "BooleanComparison", "data")
sys.path.insert(0, DATA_HELPER_DIR)

import thingi_pairs as tp  # noqa: E402

PLAN_SEED = 0x55_2026_12_22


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
            "pass a directory outside the workspace (e.g. /tmp/thingi10k_ss)."
        )


def shuffle_splitmix(items, rng):
    arr = list(items)
    for i in range(len(arr) - 1, 0, -1):
        j = rng.below(i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


def find_cached_mesh(meshes_dir, model_id):
    if not os.path.isdir(meshes_dir):
        return None
    prefix = f"{model_id}."
    for name in os.listdir(meshes_dir):
        if name.startswith(prefix) and not name.endswith(".part"):
            return os.path.join(meshes_dir, name)
    return None


def cmd_plan(args):
    ensure_outside_repository(args.out)
    clean = tp.read_clean()
    rng = tp.SplitMix64(PLAN_SEED)
    # Diverse clean Thingi10K meshes up to 30k triangles (covers simple CAD parts to complex multi-hole organic sections)
    pool = [r for r in clean if 20 <= r[1] <= 30000]
    picked = shuffle_splitmix(pool, rng)[: args.models]
    plan = {
        "seed": hex(PLAN_SEED),
        "model_count": len(picked),
        "models": [{"id": k, "tris": tris} for k, tris in picked],
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(plan, f, indent=2)
    print(f"Wrote plan ({len(picked)} models, seed={hex(PLAN_SEED)}) to {args.out}")


def cmd_fetch(args):
    ensure_outside_repository(args.data_dir)
    meshes_dir = os.path.join(args.data_dir, "meshes")
    os.makedirs(meshes_dir, exist_ok=True)
    with open(args.plan) as f:
        models = json.load(f)["models"]
    if args.limit is not None:
        models = models[: args.limit]

    files = tp.file_list(args.data_dir)
    todo = []
    missing = 0
    for m in models:
        mid = m["id"]
        if find_cached_mesh(meshes_dir, mid) is not None:
            continue
        if mid not in files:
            missing += 1
            continue
        rel = files[mid]
        dst = os.path.join(meshes_dir, os.path.basename(rel))
        todo.append((mid, f"{tp.BASE}/resolve/main/{rel}", dst))

    print(
        f"Models={len(models)}, cached={len(models) - len(todo) - missing}, "
        f"to_fetch={len(todo)}, missing_index={missing}"
    )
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
            if done % 20 == 0 or done == len(todo):
                print(f"  fetched {done}/{len(todo)}")


def benchmark_dll():
    return os.path.join(HERE, "bin", "Release", "net10.0", "StraightSkeletonBenchmark.dll")


def cmd_run(args):
    ensure_outside_repository(args.data_dir)
    ensure_outside_repository(args.out)
    meshes_dir = os.path.join(args.data_dir, "meshes")
    with open(args.plan) as f:
        models = json.load(f)["models"]

    subprocess.run(
        ["dotnet", "build", os.path.join(HERE, "StraightSkeletonBenchmark.csproj"), "-c", "Release"],
        cwd=REPO_ROOT,
        check=True,
    )
    dll = benchmark_dll()

    # Always run canary first (Rule 2)
    subprocess.run(["dotnet", dll, "canary"], check=True)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    rows = []
    if args.resume and os.path.exists(args.out):
        with open(args.out) as f:
            for ln in f:
                ln = ln.strip()
                if ln:
                    rows.append(json.loads(ln))
    seen_models = {r["model_id"] for r in rows}
    t_wall_start = time.monotonic()
    wasted_sec = 0.0
    timeouts = 0
    errors = 0

    candidates = []
    for idx, m in enumerate(models):
        mid = m["id"]
        if mid in seen_models:
            continue
        mpath = find_cached_mesh(meshes_dir, mid)
        if mpath:
            candidates.append((idx, mid, mpath))

    # Process in deterministic batches using ThreadPoolExecutor so we collect >= target_sections without waste
    mode = "a" if args.resume else "w"
    cursor = 0
    batch_size = max(args.jobs * 2, 8)

    def _run_model(item):
        idx, mid, mpath = item
        t0 = time.monotonic()
        try:
            proc = subprocess.run(
                ["dotnet", dll, "slice-run", mpath, mid, str(args.per_model), str(args.pow2_max_verts)],
                capture_output=True,
                text=True,
                timeout=args.timeout,
            )
            elapsed = time.monotonic() - t0
            if proc.returncode != 0:
                return (idx, mid, "error", elapsed, [], proc.stderr.strip()[:160])
            out_rows = []
            for ln in proc.stdout.splitlines():
                ln = ln.strip()
                if ln.startswith("{"):
                    out_rows.append((ln, json.loads(ln)))
            return (idx, mid, "ok", elapsed, out_rows, "")
        except subprocess.TimeoutExpired:
            return (idx, mid, "timeout", time.monotonic() - t0, [], "")

    with open(args.out, mode) as out_f, ThreadPoolExecutor(max_workers=args.jobs) as ex:
        while len(rows) < args.target_sections and cursor < len(candidates):
            need_models = max(1, (args.target_sections - len(rows) + args.per_model - 1) // args.per_model)
            take = min(batch_size, max(args.jobs, need_models + 2), len(candidates) - cursor)
            batch = candidates[cursor : cursor + take]
            cursor += take

            results = list(ex.map(_run_model, batch))
            for idx, mid, st, elapsed, out_rows, err in results:
                if len(rows) >= args.target_sections:
                    break
                if st == "timeout":
                    wasted_sec += elapsed
                    timeouts += 1
                    print(f"  [TIMEOUT] model={mid} after {args.timeout}s")
                    continue
                if st == "error":
                    wasted_sec += elapsed
                    errors += 1
                    print(f"  [ERROR] model={mid} err={err}")
                    continue
                if not out_rows:
                    wasted_sec += elapsed
                    continue
                for ln, obj in out_rows:
                    if len(rows) >= args.target_sections:
                        break
                    rows.append(obj)
                    out_f.write(ln + "\n")
            out_f.flush()
            wrong_so_far = sum(1 for r in rows if r["full_outcome"] == "wrong" or r["bevel_outcome"] == "wrong")
            print(f"  collected {len(rows)}/{args.target_sections} sections (wrong={wrong_so_far}, timeouts={timeouts})")

    wall_total = time.monotonic() - t_wall_start
    print(f"Finished: sections={len(rows)}, wall={wall_total:.2f}s, cpu_wasted={wasted_sec:.2f}s, timeouts={timeouts}, proc_errors={errors}")
    print_summary(rows)
    total_wrong = sum(1 for r in rows if r["full_outcome"] == "wrong" or r["bevel_outcome"] == "wrong")
    if total_wrong > 0 or errors > 0:
        sys.exit(1)


def percentile(sorted_vals, pct):
    if not sorted_vals:
        return 0.0
    k = (len(sorted_vals) - 1) * pct
    lo = int(k)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = k - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def bucket_name(v):
    if v <= 16:
        return "3-16"
    if v <= 32:
        return "17-32"
    if v <= 64:
        return "33-64"
    if v <= 128:
        return "65-128"
    if v <= 256:
        return "129-256"
    if v <= 512:
        return "257-512"
    return "513+"


BUCKET_ORDER = ["3-16", "17-32", "33-64", "65-128", "129-256", "257-512", "513+"]


def print_summary(rows):
    n = len(rows)
    if n == 0:
        print("No rows.")
        return

    for label, out_k, st_k, rsn_k, ms_k in [
        ("FullRoof", "full_outcome", "full_status", "full_reason", "full_ms"),
        ("Bevel(35%)", "bevel_outcome", "bevel_status", "bevel_reason", "bevel_ms"),
    ]:
        c = Counter(r[out_k] for r in rows)
        print(f"\n=== {label} ({n} plane sections across {len({r['model_id'] for r in rows})} Thingi10K models) ===")
        print(f"  right={c['right']} ({100.0*c['right']/n:.1f}%), refused={c['refused']} ({100.0*c['refused']/n:.1f}%), wrong={c['wrong']}")
        if c["refused"] > 0:
            reasons = Counter(f"{r[st_k]}: {r[rsn_k][:80]}" for r in rows if r[out_k] == "refused")
            print("  Refusal breakdown:")
            for k, cnt in reasons.most_common(10):
                print(f"    {cnt:4d}x  {k}")
        if c["wrong"] > 0:
            print("  WRONG CASES:")
            for r in rows:
                if r[out_k] == "wrong":
                    print(f"    model={r['model_id']} {r['slice_tag']} v={r['vertex_count']} h={r['hole_count']}: {r[rsn_k]}")

        by_b = defaultdict(list)
        by_b_out = defaultdict(Counter)
        for r in rows:
            b = bucket_name(r["vertex_count"])
            by_b[b].append(r[ms_k])
            by_b_out[b][r[out_k]] += 1

        print(f"\n  Time per vertex count ({label}):")
        print(f"  {'Vertices':<10} {'N':>4} {'Right':>6} {'Ref':>5} {'Wrong':>6} {'Med ms':>9} {'P95 ms':>9} {'Max ms':>9}")
        for b in BUCKET_ORDER:
            vals = sorted(by_b[b])
            if not vals:
                continue
            bc = by_b_out[b]
            print(
                f"  {b:<10} {len(vals):>4} {bc['right']:>6} {bc['refused']:>5} {bc['wrong']:>6} "
                f"{percentile(vals, 0.5):>9.2f} {percentile(vals, 0.95):>9.2f} {vals[-1]:>9.2f}"
            )

    p2_chk = sum(1 for r in rows if r.get("pow2_checked"))
    p2_ok = sum(1 for r in rows if r.get("pow2_checked") and r.get("pow2_passed"))
    holes_total = sum(1 for r in rows if r.get("hole_count", 0) > 0)
    over_20s = sum(1 for r in rows if r["full_ms"] > 20000.0 or r["bevel_ms"] > 20000.0)
    print(f"\n  With holes: {holes_total}/{n}, 2^k bit-identical checked: {p2_ok}/{p2_chk}, calls > 20s: {over_20s}")


def cmd_summarize(args):
    rows = []
    with open(args.input) as f:
        for ln in f:
            ln = ln.strip()
            if ln:
                rows.append(json.loads(ln))
    print_summary(rows)


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("plan")
    sp.add_argument("--models", type=int, default=160)
    sp.add_argument("--out", required=True)
    sp.set_defaults(func=cmd_plan)

    sf = sub.add_parser("fetch")
    sf.add_argument("--plan", required=True)
    sf.add_argument("--data-dir", required=True)
    sf.add_argument("--limit", type=int, default=None)
    sf.add_argument("--jobs", type=int, default=8)
    sf.set_defaults(func=cmd_fetch)

    sr = sub.add_parser("run")
    sr.add_argument("--plan", required=True)
    sr.add_argument("--data-dir", required=True)
    sr.add_argument("--out", required=True)
    sr.add_argument("--target-sections", type=int, default=200)
    sr.add_argument("--per-model", type=int, default=3)
    sr.add_argument("--pow2-max-verts", type=int, default=200)
    sr.add_argument("--timeout", type=int, default=90)
    sr.add_argument("--jobs", type=int, default=4)
    sr.add_argument("--resume", action="store_true")
    sr.set_defaults(func=cmd_run)

    ss = sub.add_parser("summarize")
    ss.add_argument("--input", required=True)
    ss.set_defaults(func=cmd_summarize)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
