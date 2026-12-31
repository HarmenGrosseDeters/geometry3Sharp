#!/usr/bin/env python3
"""Shard runner for the 80-model PR #4744 2map(flatMerge, after) vs master vs xatlas comparison."""
import csv
import json
import os
import subprocess
import sys
import urllib.request

THINGI_BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/"
WEB_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
PAD = "0.00390625"  # 4 / 1024
RES = "1024"
SAMPLES = "100000"
TIMEOUT_ATLAS = 180
TIMEOUT_EVAL = 180
MAX_FACES = 20000
USABLE_OURS = ("Success", "DistortionLimitExceeded", "ChartLimitExceeded")

SHARDS = {
    "thingi_a": ("thingi", "demos/PrintPrep/data/random_order.csv", "benchmarks/UVAtlasBenchmark/exclude_thingi.txt", 5000, 5500, 20),
    "thingi_b": ("thingi", "demos/PrintPrep/data/random_order.csv", "benchmarks/UVAtlasBenchmark/exclude_thingi.txt", 5500, 6000, 20),
    "web_a": ("web", "demos/PrintPrep/data/web_random_order.csv", "benchmarks/UVAtlasBenchmark/exclude_web.txt", 400, 600, 20),
    "web_b": ("web", "demos/PrintPrep/data/web_random_order.csv", "benchmarks/UVAtlasBenchmark/exclude_web.txt", 600, 800, 20),
}


def last_json(text):
    for line in reversed(text.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            try:
                return json.loads(line)
            except ValueError:
                pass
    return None


def run_cmd(cmd, timeout):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout, p.stderr
    except subprocess.TimeoutExpired:
        return None, "", "timeout"


def safe_unlink(path):
    try:
        if path and os.path.exists(path):
            os.remove(path)
    except OSError:
        pass


def fetch_mesh(source, row_idx, r, data_dir):
    base = THINGI_BASE if source == "thingi" else WEB_BASE
    ext = os.path.splitext(r["path"])[1].lower()
    dest = os.path.join(data_dir, f"{row_idx:04d}_{r['file_id']}{ext}")
    if os.path.exists(dest):
        return dest
    try:
        urllib.request.urlretrieve(base + r["path"], dest + ".part")
        os.replace(dest + ".part", dest)
        return dest
    except Exception:
        safe_unlink(dest + ".part")
        return None


def eval_one(eval_dll, mesh_path, uv_path, tool, prod):
    ms = prod.get("ms")
    st = prod.get("status", "unknown")
    cmd = [
        "dotnet", eval_dll, "measures", mesh_path, uv_path,
        "--tool", tool,
        "--ms", "NaN" if ms is None else repr(float(ms)),
        "--status", st,
        "--res", RES,
        "--samples", SAMPLES,
    ]
    rc, out, err = run_cmd(cmd, TIMEOUT_EVAL)
    row = last_json(out) if rc == 0 else None
    if row is None:
        row = {
            "file": os.path.basename(mesh_path),
            "tool": tool,
            "status": "eval_failed",
            "producer_status": st,
            "error": (err or "")[-300:],
        }
    row["ms"] = ms
    for k in (
        "float_defects",
        "merged_charts",
        "selected_candidate",
        "unfolded_charts",
        "chart_limit",
        "padding_lowered",
        "components",
        "repair_passes",
    ):
        if k in prod:
            row[k] = prod[k]
    if "error" in prod and "error" not in row:
        row["producer_error"] = prod["error"]
    return row


def run_atlas(dll, mesh_path, out_obj):
    rc, out, err = run_cmd(["dotnet", dll, "atlas", mesh_path, out_obj, "--padding", PAD], TIMEOUT_ATLAS)
    prod = last_json(out) if rc == 0 else None
    if prod is None:
        st = "timeout" if rc is None else "crash"
        prod = {"status": st, "ms": TIMEOUT_ATLAS * 1000.0 if rc is None else None, "error": (err or "")[-200:]}
    return prod


def run_xatlas(xatlas_bin, in_obj, out_obj):
    rc, out, err = run_cmd([xatlas_bin, in_obj, out_obj, "--res", RES, "--pad", "4"], TIMEOUT_ATLAS)
    prod = last_json(out) if rc == 0 else None
    if prod is None:
        st = "timeout" if rc is None else "crash"
        prod = {"status": st, "ms": TIMEOUT_ATLAS * 1000.0 if rc is None else None, "error": (err or "")[-200:]}
    return prod


def main():
    if len(sys.argv) != 7:
        sys.exit("usage: run_2map_shard.py shard master_dll new_dll xatlas_bin data_dir out_jsonl")
    shard, master_dll, new_dll, xatlas_bin, data_dir, out_jsonl = sys.argv[1:7]
    if shard not in SHARDS:
        sys.exit(f"unknown shard: {shard}")
    if not os.access(xatlas_bin, os.X_OK):
        sys.exit(f"xatlas binary not executable: {xatlas_bin}")

    source, csv_path, excl_path, lo, hi, target = SHARDS[shard]
    os.makedirs(data_dir, exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(out_jsonl)), exist_ok=True)

    # Canary on both binaries before evaluating any real model
    for name, dll in (("master", master_dll), ("new", new_dll)):
        rc, out, err = run_cmd(["dotnet", dll, "canary"], 60)
        print(f"[{shard}] canary {name}: rc={rc} {out.strip()}", flush=True)
        if rc != 0 or "CANARY PASS" not in out:
            sys.exit(f"canary failed for {name}: {err[-300:]}")

    with open(excl_path, encoding="utf-8") as f:
        excluded = {line.strip() for line in f if line.strip()}
    with open(csv_path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    skips = {"excluded": 0, "fetch_fail": 0, "geom_fail": 0, "too_large": 0, "non_technical": 0, "to_obj_fail": 0}
    done = 0
    with open(out_jsonl, "w", encoding="utf-8") as outf:
        for idx in range(lo, min(hi, len(rows))):
            if done >= target:
                break
            r = rows[idx]
            fid = r["file_id"].strip()
            if fid in excluded:
                skips["excluded"] += 1
                continue
            mesh_path = fetch_mesh(source, idx, r, data_dir)
            if not mesh_path:
                skips["fetch_fail"] += 1
                continue
            stem = f"{idx:04d}_{fid}"
            in_obj = os.path.join(data_dir, stem + "_in.obj")
            m_obj = os.path.join(data_dir, stem + "_master.obj")
            n_obj = os.path.join(data_dir, stem + "_new.obj")
            x_obj = os.path.join(data_dir, stem + "_xatlas.obj")
            try:
                rc, out, _ = run_cmd(["dotnet", new_dll, "geom-stats", mesh_path], 60)
                gst = last_json(out) if rc == 0 else None
                if not gst or gst.get("status") != "ok" or gst.get("faces", 0) <= 0:
                    skips["geom_fail"] += 1
                    continue
                if gst["faces"] > MAX_FACES:
                    skips["too_large"] += 1
                    continue
                if source == "thingi" and gst.get("geom_class") != "technical":
                    skips["non_technical"] += 1
                    continue

                rc, _, _ = run_cmd(["dotnet", new_dll, "to-obj", mesh_path, in_obj], 60)
                if rc != 0 or not os.path.exists(in_obj):
                    skips["to_obj_fail"] += 1
                    continue

                if done % 2 == 0:
                    pm = run_atlas(master_dll, mesh_path, m_obj)
                    pn = run_atlas(new_dll, mesh_path, n_obj)
                else:
                    pn = run_atlas(new_dll, mesh_path, n_obj)
                    pm = run_atlas(master_dll, mesh_path, m_obj)
                px = run_xatlas(xatlas_bin, in_obj, x_obj)

                m_ok = pm.get("status") in USABLE_OURS and os.path.exists(m_obj)
                n_ok = pn.get("status") in USABLE_OURS and os.path.exists(n_obj)
                x_ok = px.get("status") == "ok" and os.path.exists(x_obj)

                em = eval_one(new_dll, mesh_path, m_obj if m_ok else "-", "master", pm)
                en = eval_one(new_dll, mesh_path, n_obj if n_ok else "-", "new", pn)
                ex = eval_one(new_dll, mesh_path, x_obj if x_ok else "-", "xatlas", px)

                rec = {
                    "shard": shard,
                    "source": source,
                    "row": idx,
                    "file_id": fid,
                    "path": r["path"],
                    "geom": gst,
                    "master": em,
                    "new": en,
                    "xatlas": ex,
                }
                outf.write(json.dumps(rec) + "\n")
                outf.flush()
                done += 1
                print(
                    f"[{shard}] {done:2d}/{target} row={idx} id={fid[:12]} faces={gst['faces']} "
                    f"cls={gst.get('geom_class')} "
                    f"m={pm.get('status')}/{em.get('coverage')} "
                    f"n={pn.get('status')}/{en.get('coverage')}[{pn.get('selected_candidate')}] "
                    f"x={px.get('status')}/{ex.get('coverage')}",
                    flush=True,
                )
            finally:
                for p in (mesh_path, in_obj, m_obj, n_obj, x_obj):
                    safe_unlink(p)
        summary = {"shard": shard, "done": done, "target": target, "skips": skips}
        print("SUMMARY " + json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
