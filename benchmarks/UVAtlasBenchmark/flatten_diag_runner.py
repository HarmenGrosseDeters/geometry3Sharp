#!/usr/bin/env python3
"""Download specified Objaverse .glb models at runtime, run web-diagnose --diag-flatten, delete models, keep JSON only."""
import argparse
import csv
import os
import subprocess
import time
import urllib.request

HF_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"


def download(url, dst):
    for attempt in range(3):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "g3-flatten-diag"})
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="demos/PrintPrep/data/web_random_order.csv")
    ap.add_argument("--models", required=True)
    ap.add_argument("--dll", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--timeout-s", type=int, default=1500)
    args = ap.parse_args()

    os.makedirs(args.work, exist_ok=True)
    os.makedirs(args.out_dir, exist_ok=True)
    with open(args.csv, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    for tok in args.models.split(","):
        tok = tok.strip()
        if not tok:
            continue
        idx = int(tok)
        if 2800 <= idx <= 2999:
            raise SystemExit(f"refusing reserved index {idx}")
        rec = rows[idx]
        if rec["stratum"] not in ("web-by", "web-cc0"):
            print(f"SKIP {idx:04d} license={rec['stratum']}", flush=True)
            continue
        glb = os.path.join(args.work, f"{idx:04d}_{rec['file_id']}.glb")
        out_json = os.path.join(args.out_dir, f"diag_{idx:04d}.json")
        try:
            nbytes = download(HF_BASE + rec["path"], glb)
            print(f"=== [{idx:04d}] {rec['file_id'][:8]} ({nbytes/1e6:.2f}MB) timeout={args.timeout_s}s ===", flush=True)
            cmd = [
                "dotnet", args.dll, "web-diagnose", glb, "-",
                "--timeout", str(args.timeout_s),
                "--out-json", out_json,
                "--diag-flatten",
            ]
            t0 = time.monotonic()
            proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=args.timeout_s + 90)
            dt = time.monotonic() - t0
            print(f"DONE [{idx:04d}] rc={proc.returncode} wall={dt:.1f}s json_exists={os.path.exists(out_json)}", flush=True)
            if proc.returncode != 0 or not os.path.exists(out_json):
                print(proc.stdout[-2000:], flush=True)
        finally:
            if os.path.exists(glb):
                os.remove(glb)


if __name__ == "__main__":
    main()
