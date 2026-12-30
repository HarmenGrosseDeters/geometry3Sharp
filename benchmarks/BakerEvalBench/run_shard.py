#!/usr/bin/env python3
"""Orchestrate prep, interleaved 4-DLL 2048x2048 bake benchmark, bit-identity check, and 12-view comparison."""
import argparse
import json
import os
import shutil
import statistics
import subprocess
import sys

TAGS = ["master", "base", "nocand", "cand"]
SCHEDULE = [
    ("master", 0), ("base", 0), ("nocand", 0), ("cand", 0),
    ("cand", 1), ("nocand", 1), ("base", 1), ("master", 1),
    ("master", 2), ("base", 2), ("nocand", 2), ("cand", 2),
]


def run_cmd(cmd, timeout=300):
    return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-dir", required=True)
    ap.add_argument("--bin-root", required=True)
    ap.add_argument("--work-dir", required=True)
    ap.add_argument("--res", type=int, default=2048)
    ap.add_argument("--uv-timeout", type=int, default=120)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    manifest = json.load(open(os.path.join(args.data_dir, "manifest.json"), encoding="utf-8"))
    selected = manifest["selected"]
    bin_cand = os.path.join(args.bin_root, "cand", "BakerEvalBench")
    prep_root = os.path.join(args.work_dir, "prep")
    frame_root = os.path.join(args.work_dir, "frames")
    tmp_json = os.path.join(args.work_dir, "tmp_json")
    os.makedirs(prep_root, exist_ok=True)
    os.makedirs(frame_root, exist_ok=True)
    os.makedirs(tmp_json, exist_ok=True)

    models_out = []
    bit_mismatches = 0

    for entry in selected:
        idx = entry["idx"]
        mid = entry["id"]
        mdir = os.path.join(args.data_dir, "extracted", mid)
        meta_path = os.path.join(mdir, "meta.json")
        prep_dir = os.path.join(prep_root, f"{idx:04d}")
        os.makedirs(prep_dir, exist_ok=True)

        print(f"=== [{idx:04d}] {mid[:8]} prep ===", flush=True)
        pr = run_cmd([bin_cand, "prep", "--meta", meta_path, "--out-dir", prep_dir, "--uv-timeout", str(args.uv_timeout)], timeout=600)
        print(pr.stdout, end="", flush=True)
        pm_path = os.path.join(prep_dir, "prep_meta.json")
        if not os.path.exists(pm_path):
            models_out.append({"idx": idx, "id": mid, "status": "prep_crash", "log_tail": pr.stdout[-400:]})
            shutil.rmtree(prep_dir, ignore_errors=True)
            continue

        prep_meta = json.load(open(pm_path, encoding="utf-8"))
        if prep_meta.get("status") != "ok":
            models_out.append(prep_meta)
            shutil.rmtree(prep_dir, ignore_errors=True)
            continue

        case_results = []
        orig_views = os.path.join(prep_dir, "orig_views.bin")
        for cinfo in prep_meta["cases"]:
            cname = cinfo["name"]
            if cinfo["uv_status"] != "ok":
                case_results.append({"name": cname, "uv_status": cinfo["uv_status"], "uv_cov": cinfo["uv_cov"], "uv_charts": cinfo["uv_charts"], "uv_ms": cinfo["uv_ms"]})
                continue

            runs = {t: [] for t in TAGS}
            failed_tag = None
            for tag, rep in SCHEDULE:
                exe = os.path.join(args.bin_root, tag, "BakerEvalBench")
                oj = os.path.join(tmp_json, f"{idx:04d}_{cname}_{tag}_{rep}.json")
                cmd = [exe, "eval", "--prep-dir", prep_dir, "--dll-tag", tag, "--case", cname, "--res", str(args.res), "--out", oj]
                if rep == 0:
                    fp = os.path.join(frame_root, f"{idx:04d}_{cname}_{tag}.bin")
                    cmd += ["--save-frames", "--frames-out", fp]
                er = run_cmd(cmd, timeout=300)
                print(er.stdout, end="", flush=True)
                if er.returncode != 0 or not os.path.exists(oj):
                    failed_tag = f"{tag}:{rep}:rc={er.returncode}"
                    break
                rdat = json.load(open(oj, encoding="utf-8"))
                if rdat.get("status") != "ok":
                    failed_tag = f"{tag}:{rep}:{rdat.get('status')}"
                    break
                runs[tag].append(rdat)

            if failed_tag:
                case_results.append({"name": cname, "uv_status": "ok", "eval_error": failed_tag})
                for t in TAGS:
                    fp = os.path.join(frame_root, f"{idx:04d}_{cname}_{t}.bin")
                    if os.path.exists(fp):
                        os.remove(fp)
                continue

            # Verify bit-identity of nocand vs cand
            ref_n = runs["nocand"][0]
            ref_c = runs["cand"][0]
            hash_keys = ["hash_bc", "hash_mr", "hash_em", "hash_cov", "hash_unc"]
            bit_ident = all(ref_n[k] == ref_c[k] for k in hash_keys)
            if not bit_ident:
                bit_mismatches += 1
                print(f"  !! BIT MISMATCH [{idx:04d}] {cname} nocand vs cand !!", flush=True)

            # Verify determinism across reps
            rep_det = all(
                all(runs[t][r][k] == runs[t][0][k] for k in hash_keys for r in (1, 2))
                for t in TAGS
            )

            medians = {t: round(statistics.median([x["bake_ms"] for x in runs[t]]), 1) for t in TAGS}
            raw_ms = {t: [round(x["bake_ms"], 1) for x in runs[t]] for t in TAGS}
            counts = {
                t: {
                    "covered": runs[t][0]["covered_texels"],
                    "uncertain": runs[t][0]["uncertain_texels"],
                    "unmatched": runs[t][0]["unmatched_texels"],
                }
                for t in TAGS
            }

            cmp_res = {}
            master_fp = os.path.join(frame_root, f"{idx:04d}_{cname}_master.bin")
            for t in ("base", "nocand", "cand"):
                tfp = os.path.join(frame_root, f"{idx:04d}_{cname}_{t}.bin")
                cj = os.path.join(tmp_json, f"{idx:04d}_{cname}_cmp_{t}.json")
                cr = run_cmd([bin_cand, "compare", "--orig", orig_views, "--master", master_fp, "--target", tfp, "--out", cj], timeout=120)
                if cr.returncode == 0 and os.path.exists(cj):
                    cmp_res[t] = json.load(open(cj, encoding="utf-8"))

            for t in TAGS:
                fp = os.path.join(frame_root, f"{idx:04d}_{cname}_{t}.bin")
                if os.path.exists(fp):
                    os.remove(fp)

            case_results.append({
                "name": cname,
                "uv_status": "ok",
                "uv_cov": cinfo["uv_cov"],
                "uv_charts": cinfo["uv_charts"],
                "uv_ms": cinfo["uv_ms"],
                "low_verts": cinfo["low_verts"],
                "low_tris": cinfo["low_tris"],
                "bit_ident_nocand_cand": bit_ident,
                "rep_deterministic": rep_det,
                "median_ms": medians,
                "raw_ms": raw_ms,
                "texels": counts,
                "compare": cmp_res,
            })

        prep_meta["cases"] = case_results
        models_out.append(prep_meta)
        shutil.rmtree(prep_dir, ignore_errors=True)

    summary = {"bit_mismatches": bit_mismatches, "models": models_out}
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"SHARD DONE: models={len(models_out)} bit_mismatches={bit_mismatches}", flush=True)


if __name__ == "__main__":
    main()
