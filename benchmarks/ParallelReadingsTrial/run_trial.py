#!/usr/bin/env python3
"""Benchmark runner for #4467: side-by-side orientation readings of MeshRobustRepair.

Draws from demos/PrintPrep/data/web_random_order.csv shuffled with fixed seed 20261228,
downloads models into a temporary directory outside the repository, keeps the first 30
that are read twice (full_ran == True under serial 4-thread run), runs serial vs parallel
interleaved in fresh subprocesses (separate OS peak RSS per run), checks bit-identical
hashes across serial/parallel and 1/2/4 threads, and deletes every downloaded model afterwards.
"""
import argparse
import csv
import json
import os
import random
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
import urllib.request

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WEB_CSV = os.path.join(REPO_ROOT, "demos", "PrintPrep", "data", "web_random_order.csv")
HF_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
DLL = os.path.join(REPO_ROOT, "benchmarks", "ParallelReadingsTrial", "bin", "Release", "net10.0", "ParallelReadingsTrial.dll")


def download(rel_path, dst):
    url = HF_BASE + rel_path
    req = urllib.request.Request(url, headers={"User-Agent": "geometry3Sharp-bench/1.0"})
    with urllib.request.urlopen(req, timeout=60) as r, open(dst, "wb") as f:
        shutil.copyfileobj(r, f)


def run_one(mesh_path, mode, threads, max_tris, timeout_s):
    cmd = ["dotnet", DLL, "repair", mesh_path, mode, str(threads), "--max-tris", str(max_tris), "--timeout-s", str(timeout_s)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s + 45)
    except subprocess.TimeoutExpired:
        return {"parse_ok": True, "timed_out": True, "error": "subprocess_timeout", "ms": timeout_s * 1000.0}
    if proc.returncode != 0:
        return {"parse_ok": False, "error": f"rc={proc.returncode} {proc.stderr.strip()[:200]}"}
    lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip().startswith("{")]
    if not lines:
        return {"parse_ok": False, "error": "no_json"}
    return json.loads(lines[-1])


def key_fields(r):
    return (
        r.get("apply_ok"),
        r.get("timed_out"),
        r.get("result_path"),
        r.get("result_reason"),
        r.get("exact_reason"),
        r.get("used_full"),
        r.get("out_verts"),
        r.get("out_tris"),
        r.get("mesh_hash"),
    )


def build_summary(args, selected, skipped, next_idx, complete):
    total_ser = sum(x["ser_ms"] for x in selected)
    total_par = sum(x["par_ms"] for x in selected)
    total_ser0 = sum(x["ser_runs_ms"][0] for x in selected if len(x["ser_runs_ms"]) >= 2)
    total_ser1 = sum(x["ser_runs_ms"][1] for x in selected if len(x["ser_runs_ms"]) >= 2)
    ctrl_delta_pct = (total_ser1 - total_ser0) / total_ser0 * 100.0 if total_ser0 > 0 else 0.0
    delta_pct = (total_par - total_ser) / total_ser * 100.0 if total_ser > 0 else 0.0
    slower = [x for x in selected if x["par_ms"] > x["ser_ms"]]
    ratios_pk = [x["par_peak_mb"] / x["ser_peak_mb"] for x in selected if x["ser_peak_mb"] > 0]
    total_mismatch = sum(len(x["mismatches"]) for x in selected)
    return {
        "seed": args.seed,
        "target": args.target,
        "complete": complete,
        "next_idx": next_idx,
        "found": len(selected),
        "skipped": skipped,
        "total_ser_ms": round(total_ser, 1),
        "total_par_ms": round(total_par, 1),
        "total_delta_pct": round(delta_pct, 2),
        "control_ser0_ms": round(total_ser0, 1),
        "control_ser1_ms": round(total_ser1, 1),
        "control_delta_pct": round(ctrl_delta_pct, 2),
        "median_speedup_pct": round(statistics.median((x["par_ms"] - x["ser_ms"]) / x["ser_ms"] * 100.0 for x in selected), 2) if selected else 0.0,
        "median_peak_ratio": round(statistics.median(ratios_pk), 3) if ratios_pk else 0.0,
        "max_peak_ratio": round(max(ratios_pk), 3) if ratios_pk else 0.0,
        "max_par_peak_mb": round(max(x["par_peak_mb"] for x in selected), 2) if selected else 0.0,
        "launched_count": sum(1 for x in selected if x["par_launched"]),
        "cancelled_count": sum(1 for x in selected if x["par_cancelled"]),
        "slower_count": len(slower),
        "mismatch_count": total_mismatch,
        "models": selected,
    }


def save_checkpoint(path, summary):
    if not path:
        return
    tmp_path = path + ".tmp"
    with open(tmp_path, "w") as w:
        json.dump(summary, w, indent=2)
    os.replace(tmp_path, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=20261228)
    ap.add_argument("--target", type=int, default=30)
    ap.add_argument("--max-scan", type=int, default=500)
    ap.add_argument("--max-tris", type=int, default=150000)
    ap.add_argument("--timeout-s", type=float, default=60.0)
    ap.add_argument("--rounds", type=int, default=2)
    ap.add_argument("--out", default="")
    ap.add_argument("--parity-count", type=int, default=10)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--time-budget-s", type=float, default=0.0)
    args = ap.parse_args()

    # 1. Canary
    cproc = subprocess.run(["dotnet", DLL, "canary"], capture_output=True, text=True, timeout=60)
    print(cproc.stdout.strip(), flush=True)
    if cproc.returncode != 0:
        print(cproc.stderr.strip(), file=sys.stderr)
        sys.exit(1)

    with open(WEB_CSV, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    rows.sort(key=lambda r: r["file_id"])
    rng = random.Random(args.seed)
    rng.shuffle(rows)

    selected = []
    skipped = {"download_fail": 0, "parse_fail": 0, "too_large": 0, "single_reading": 0, "second_skipped": 0, "timeout_or_error": 0}
    start_idx = 0
    if args.resume and args.out and os.path.exists(args.out):
        with open(args.out) as f:
            state = json.load(f)
        selected = state.get("models", [])
        skipped = state.get("skipped", skipped)
        start_idx = state.get("next_idx", 0)
        print(f"Resuming from idx={start_idx}, found={len(selected)}/{args.target}", flush=True)

    t_start = time.monotonic()
    tmp = tempfile.mkdtemp(prefix="g7_4467_")
    next_idx = start_idx
    complete = False
    try:
        print(f"Scanning shuffled web_random_order.csv (seed={args.seed}, total={len(rows)}, start={start_idx}) for first {args.target} files read twice...", flush=True)
        for idx in range(start_idx, min(args.max_scan, len(rows))):
            if len(selected) >= args.target:
                complete = True
                break
            if args.time_budget_s > 0 and (time.monotonic() - t_start) >= args.time_budget_s:
                print(f"Time budget {args.time_budget_s:.0f}s reached at idx={idx}, found={len(selected)}/{args.target}", flush=True)
                break
            row = rows[idx]
            next_idx = idx + 1
            fid = row["file_id"]
            dst = os.path.join(tmp, f"{fid}.glb")
            try:
                download(row["path"], dst)
            except Exception:
                skipped["download_fail"] += 1
                if os.path.exists(dst):
                    os.remove(dst)
                continue
            r_ser = run_one(dst, "serial", 4, args.max_tris, args.timeout_s)
            if not r_ser.get("parse_ok"):
                skipped["parse_fail"] += 1
                os.remove(dst)
                continue
            if r_ser.get("in_tris", 0) > args.max_tris:
                skipped["too_large"] += 1
                os.remove(dst)
                continue
            if r_ser.get("timed_out") or r_ser.get("error"):
                skipped["timeout_or_error"] += 1
                print(f"    skip {fid}: timeout/error ({r_ser.get('ms', 0):.0f}ms) {(r_ser.get('error') or '')[:80]}", flush=True)
                os.remove(dst)
                continue
            if not r_ser.get("full_ran"):
                if r_ser.get("second_skipped"):
                    skipped["second_skipped"] += 1
                else:
                    skipped["single_reading"] += 1
                os.remove(dst)
                if next_idx % 10 == 0:
                    print(f"...scanned {next_idx}, found {len(selected)}/{args.target}, skipped={skipped}", flush=True)
                    save_checkpoint(args.out, build_summary(args, selected, skipped, next_idx, False))
                continue
            # Keep! Measure interleaved rounds + parity on first parity_count
            print(f"[{len(selected)+1:2d}/{args.target}] KEEP {fid} tris={r_ser['in_tris']} ser4={r_ser['ms']:.1f}ms used_full={r_ser['used_full']} kept={r_ser['resolves_kept']}/{r_ser['resolves_asked']} (scanned {idx+1})", flush=True)
            ser_runs = [r_ser]
            par_runs = []
            # Round 1 parallel
            par_runs.append(run_one(dst, "parallel", 4, args.max_tris, args.timeout_s))
            for rd in range(1, args.rounds):
                if rd % 2 == 1:
                    par_runs.append(run_one(dst, "parallel", 4, args.max_tris, args.timeout_s))
                    ser_runs.append(run_one(dst, "serial", 4, args.max_tris, args.timeout_s))
                else:
                    ser_runs.append(run_one(dst, "serial", 4, args.max_tris, args.timeout_s))
                    par_runs.append(run_one(dst, "parallel", 4, args.max_tris, args.timeout_s))
            # Thread-count parity checks (1, 2, 4) on first parity_count files
            parity = {}
            if len(selected) < args.parity_count:
                for th in (1, 2):
                    parity[f"ser{th}"] = run_one(dst, "serial", th, args.max_tris, args.timeout_s)
                    parity[f"par{th}"] = run_one(dst, "parallel", th, args.max_tris, args.timeout_s)
            # Delete model immediately after measuring
            os.remove(dst)

            base_key = key_fields(r_ser)
            mismatches = []
            for label, rr in [("ser4", x) for x in ser_runs] + [("par4", x) for x in par_runs] + list(parity.items()):
                if key_fields(rr) != base_key or rr.get("error"):
                    mismatches.append((label, key_fields(rr), (rr.get("error") or "")[:300]))

            ser_ms = statistics.median(x["ms"] for x in ser_runs)
            par_ms = statistics.median(x["ms"] for x in par_runs)
            ser_pks = [x.get("peak_mb", 0.0) for x in ser_runs]
            par_pks = [x.get("peak_mb", 0.0) for x in par_runs]
            ser_pk = max(ser_pks) if ser_pks else 0.0
            par_pk = max(par_pks) if par_pks else 0.0
            print(f"    -> DONE {fid}: ser={ser_ms:.1f}ms par={par_ms:.1f}ms serPk={ser_pk:.1f}MB parPk={par_pk:.1f}MB launched={all(x.get('par_launched') for x in par_runs)} cancel={any(x.get('par_cancelled') for x in par_runs)} mismatches={len(mismatches)}", flush=True)
            selected.append({
                "id": fid,
                "in_tris": r_ser["in_tris"],
                "ser_ms": round(ser_ms, 2),
                "par_ms": round(par_ms, 2),
                "ser_runs_ms": [round(x["ms"], 2) for x in ser_runs],
                "par_runs_ms": [round(x["ms"], 2) for x in par_runs],
                "ser_peak_mb": round(ser_pk, 2),
                "par_peak_mb": round(par_pk, 2),
                "ser_peak_runs_mb": [round(p, 2) for p in ser_pks],
                "par_peak_runs_mb": [round(p, 2) for p in par_pks],
                "used_full": r_ser["used_full"],
                "par_launched": all(x.get("par_launched") for x in par_runs),
                "par_cancelled": any(x.get("par_cancelled") for x in par_runs),
                "ser_resolves_asked": r_ser["resolves_asked"],
                "ser_resolves_kept": r_ser["resolves_kept"],
                "ser_roundings_kept": r_ser["roundings_kept"],
                "apply_ok": r_ser["apply_ok"],
                "result_path": r_ser["result_path"],
                "mismatches": mismatches,
                "parity_checked": len(parity) > 0,
            })
            save_checkpoint(args.out, build_summary(args, selected, skipped, next_idx, len(selected) >= args.target))

        if len(selected) >= args.target or next_idx >= min(args.max_scan, len(rows)):
            complete = True
        summary = build_summary(args, selected, skipped, next_idx, complete)
        save_checkpoint(args.out, summary)
        print("\n=== SUMMARY ===" if complete else "\n=== PAUSED ===", flush=True)
        print(json.dumps({k: v for k, v in summary.items() if k != "models"}, indent=2), flush=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
