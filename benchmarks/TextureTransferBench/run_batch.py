#!/usr/bin/env python3
"""Run TextureTransferBench one model per process with a hard kill timeout so leaked tasks never linger."""
import argparse
import glob
import json
import os
import subprocess
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-dir", required=True)
    ap.add_argument("--dll", default=os.path.join("benchmarks", "TextureTransferBench", "bin", "Release", "net10.0", "TextureTransferBench.dll"))
    ap.add_argument("--mode", default="bake", choices=["roundtrip", "bake"])
    ap.add_argument("--weld", default="exact", choices=["exact", "none"])
    ap.add_argument("--bake-mode", default="ray", choices=["ray", "orient", "closest", "both"])
    ap.add_argument("--uv-timeout", type=int, default=120)
    ap.add_argument("--repair-timeout", type=int, default=90)
    ap.add_argument("--proc-timeout", type=int, default=420)
    ap.add_argument("--taskset", default="0,1")
    ap.add_argument("--only", default="")
    ap.add_argument("--out-tag", default="run")
    args = ap.parse_args()

    manifest = json.load(open(os.path.join(args.data_dir, "manifest.json"), encoding="utf-8"))
    models = manifest["selected"]
    if args.only:
        prefixes = [p.strip() for p in args.only.split(",") if p.strip()]
        models = [m for m in models if any(m["id"].startswith(p) for p in prefixes)]

    prefix = ["taskset", "-c", args.taskset] if args.taskset else []
    if args.mode == "roundtrip":
        cmd = prefix + ["dotnet", args.dll, "--data-dir", args.data_dir, "--mode", "roundtrip", "--out-tag", args.out_tag]
        raise SystemExit(subprocess.call(cmd))

    results_dir = os.path.join(args.data_dir, f"results_{args.out_tag}")
    os.makedirs(results_dir, exist_ok=True)
    for m in models:
        short = m["id"][:8]
        cmd = [
            "timeout", "-k", "5", str(args.proc_timeout),
            *prefix, "dotnet", args.dll,
            "--data-dir", args.data_dir,
            "--mode", "bake",
            "--weld", args.weld,
            "--bake-mode", args.bake_mode,
            "--uv-timeout", str(args.uv_timeout),
            "--repair-timeout", str(args.repair_timeout),
            "--out-tag", args.out_tag,
            "--only", short,
        ]
        print(f"\n>>> [{m['idx']:04d}] {short}", flush=True)
        rc = subprocess.call(cmd)
        if rc != 0:
            print(f">>> EXIT {rc} for {short}", flush=True)
            fail_path = os.path.join(results_dir, f"{short}.json")
            if not os.path.exists(fail_path):
                with open(fail_path, "w", encoding="utf-8") as wf:
                    json.dump({"idx": m["idx"], "id": m["id"], "process_exit": rc}, wf, indent=2)

    print(f"\nCompleted batch {args.out_tag}: {len(glob.glob(os.path.join(results_dir, '*.json')))}/{len(models)} json files")


if __name__ == "__main__":
    main()
