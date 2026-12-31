#!/usr/bin/env python3
"""Interleaved A/B runner for origin/master vs perf/grow-buckets-and-incremental on Objaverse .glb models."""
import argparse
import csv
import json
import os
import subprocess
import time
import urllib.request

HF_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"


def download(url, dst):
    for attempt in range(3):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "g3-grow-ab"})
            with urllib.request.urlopen(req, timeout=120) as resp:
                data = resp.read()
            with open(dst, "wb") as wf:
                wf.write(data)
            return len(data)
        except Exception as e:
            if attempt == 2:
                raise
            print(f"retry {attempt + 1} for {url}: {e}", flush=True)
            time.sleep(2 ** attempt)


def run_one(dll, glb, out_json, timeout_s, min_tris=0, max_tris=None):
    cmd = ["dotnet", dll, "web-ab", glb, "--timeout", str(timeout_s), "--out-json", out_json]
    if min_tris > 0:
        cmd += ["--min-tris", str(min_tris)]
    if max_tris is not None:
        cmd += ["--max-tris", str(max_tris)]
    t0 = time.monotonic()
    try:
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout_s + 90)
        rc = proc.returncode
    except subprocess.TimeoutExpired:
        rc = -9
    wall = time.monotonic() - t0
    if os.path.exists(out_json):
        with open(out_json, encoding="utf-8") as f:
            return json.load(f), rc, wall
    return {"status": "Timeout" if rc == -9 else f"crash_rc_{rc}", "ms": round(wall * 1000.0, 1)}, rc, wall


def summarize_pair(idx, rec, old_r, new_r, old_first):
    old_ms = old_r.get("ms")
    new_ms = new_r.get("ms")
    speedup = round(old_ms / new_ms, 3) if (old_ms and new_ms and new_ms > 0) else None
    oh = old_r.get("atlas_hash")
    nh = new_r.get("atlas_hash")
    both_hashed = oh is not None and nh is not None
    bit_id = (oh == nh) if both_hashed else None
    return {
        "row": idx,
        "file_id": rec["file_id"],
        "stratum": rec["stratum"],
        "order": "old_then_new" if old_first else "new_then_old",
        "welded_tris": new_r.get("welded_tris", old_r.get("welded_tris")),
        "components": new_r.get("components", old_r.get("components")),
        "old_status": old_r.get("status"),
        "new_status": new_r.get("status"),
        "old_ms": old_ms,
        "new_ms": new_ms,
        "speedup": speedup,
        "old_rss_mb": old_r.get("peak_rss_mb"),
        "new_rss_mb": new_r.get("peak_rss_mb"),
        "old_charts": old_r.get("charts"),
        "new_charts": new_r.get("charts"),
        "old_over": old_r.get("charts_over_limit"),
        "new_over": new_r.get("charts_over_limit"),
        "old_cov": old_r.get("coverage"),
        "new_cov": new_r.get("coverage"),
        "old_overlap": old_r.get("overlap_pairs"),
        "new_overlap": new_r.get("overlap_pairs"),
        "old_inverted": old_r.get("inverted"),
        "new_inverted": new_r.get("inverted"),
        "atlas_hash_old": oh,
        "atlas_hash_new": nh,
        "bit_identical": bit_id,
        "old_error": old_r.get("error", ""),
        "new_error": new_r.get("error", ""),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="demos/PrintPrep/data/web_random_order.csv")
    ap.add_argument("--models", default="")
    ap.add_argument("--unused-10", action="store_true")
    ap.add_argument("--old-dll", required=True)
    ap.add_argument("--new-dll", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--timeout-s", type=int, default=600)
    args = ap.parse_args()

    os.makedirs(args.work, exist_ok=True)
    os.makedirs(args.out_dir, exist_ok=True)
    with open(args.csv, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    if args.unused_10:
        candidates = [i for i in range(600, len(rows)) if not (2800 <= i <= 2999)]
        target_count = 10
        min_tris, max_tris = 5000, 200000
    else:
        candidates = [int(t.strip()) for t in args.models.split(",") if t.strip()]
        target_count = len(candidates)
        min_tris, max_tris = 0, None

    done = 0
    for idx in candidates:
        if done >= target_count:
            break
        if 2800 <= idx <= 2999:
            raise SystemExit(f"refusing reserved index {idx}")
        rec = rows[idx]
        if rec["stratum"] not in ("web-by", "web-cc0"):
            continue
        glb = os.path.join(args.work, f"{idx:04d}_{rec['file_id']}.glb")
        old_json = os.path.join(args.work, f"{idx:04d}_old.json")
        new_json = os.path.join(args.work, f"{idx:04d}_new.json")
        pair_json = os.path.join(args.out_dir, f"ab_{idx:04d}.json")
        try:
            try:
                nbytes = download(HF_BASE + rec["path"], glb)
            except Exception as e:
                print(f"SKIP_DL [{idx:04d}] {e}", flush=True)
                continue
            print(f"=== [{idx:04d}] {rec['file_id'][:8]} ({nbytes/1e6:.2f}MB) timeout={args.timeout_s}s ===", flush=True)
            old_first = (done % 2 == 0)
            if old_first:
                old_r, _, _ = run_one(args.old_dll, glb, old_json, args.timeout_s, min_tris, max_tris)
                if args.unused_10 and old_r.get("status") in ("size_skip", "load_failed"):
                    print(f"SKIP [{idx:04d}] status={old_r.get('status')} tris={old_r.get('welded_tris')}", flush=True)
                    continue
                new_r, _, _ = run_one(args.new_dll, glb, new_json, args.timeout_s, min_tris, max_tris)
            else:
                new_r, _, _ = run_one(args.new_dll, glb, new_json, args.timeout_s, min_tris, max_tris)
                if args.unused_10 and new_r.get("status") in ("size_skip", "load_failed"):
                    print(f"SKIP [{idx:04d}] status={new_r.get('status')} tris={new_r.get('welded_tris')}", flush=True)
                    continue
                old_r, _, _ = run_one(args.old_dll, glb, old_json, args.timeout_s, min_tris, max_tris)

            pair = summarize_pair(idx, rec, old_r, new_r, old_first)
            with open(pair_json, "w", encoding="utf-8") as wf:
                json.dump(pair, wf, indent=2)
            print(
                f"DONE [{idx:04d}] tris={pair['welded_tris']} old={pair['old_status']}({pair['old_ms']}ms,{pair['old_rss_mb']}MB) "
                f"new={pair['new_status']}({pair['new_ms']}ms,{pair['new_rss_mb']}MB) "
                f"speedup={pair['speedup']}x bit_id={pair['bit_identical']}",
                flush=True,
            )
            done += 1
        finally:
            for p in (glb, old_json, new_json):
                if os.path.exists(p):
                    os.remove(p)

    print(f"SUMMARY: completed {done}/{target_count}", flush=True)
    if args.unused_10 and done < target_count:
        raise SystemExit(f"only found {done}/{target_count} usable unused models")


if __name__ == "__main__":
    main()
