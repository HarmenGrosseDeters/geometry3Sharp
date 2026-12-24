#!/usr/bin/env python3
"""Fetch and deterministically stratify Thingi10K subsets for PrintPrep, and draw the random list of web models (Objaverse).

Writes ID/path/stratum CSVs only; downloaded meshes stay under the git-ignored
data/meshes directory and are never committed.
"""

import argparse
import csv
import gzip
import json
import os
import random
import re
import tempfile
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor

BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K"
# Objaverse 1.0 (Sketchfab models as glb), revision of 2026-10-08. Every object has its own license: only CC BY ("by") and CC0 are listed.
WEB_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8"
WEB_MAX_FACES = 1_000_000
DEFECT_COLS = [
    "Closed",
    "Edge manifold",
    "Vertex manifold",
    "No degenerate faces",
    "No duplicated faces",
    "PWN",
]


def fetch(url: str, path: str) -> None:
    if os.path.exists(path):
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    # (Hugging Face counts requests per 5 minutes: the waits together are longer than that)
    for attempt in range(10):
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(path + ".part", "wb") as w:
                while chunk := r.read(1 << 20):
                    w.write(chunk)
            os.replace(path + ".part", path)
            return
        except Exception:
            if attempt == 9:
                raise
            time.sleep(min(60, (2 ** attempt) * 5))


def load_metadata(data_dir: str):
    for f in ("geometry_data.csv", "input_summary.csv"):
        fetch(f"{BASE}/resolve/main/metadata/{f}", os.path.join(data_dir, f))

    tsv_path = os.path.join(data_dir, "raw_files.tsv")
    if not os.path.exists(tsv_path):
        url = f"{BASE.replace('/datasets/', '/api/datasets/')}/tree/main/raw_meshes?limit=1000"
        out = []
        while url:
            with urllib.request.urlopen(url, timeout=120) as r:
                out.extend((x["path"], x["size"]) for x in json.load(r))
                m = re.search(r'<([^>]+)>;\s*rel="next"', r.headers.get("Link") or "")
                url = m.group(1) if m else None
        with open(tsv_path, "w", encoding="utf-8") as wf:
            wf.writelines(f"{p}\t{sz}\n" for p, sz in out)

    with open(os.path.join(data_dir, "geometry_data.csv"), encoding="utf-8") as gf:
        geom = {r["file_id"]: r for r in csv.DictReader(gf)}
    with open(os.path.join(data_dir, "input_summary.csv"), encoding="utf-8") as sf:
        summ = {r["ID"]: r for r in csv.DictReader(sf)}
    with open(tsv_path, encoding="utf-8") as tf:
        files = {p.split("/")[1].split(".")[0]: p for p, _ in (l.rstrip("\n").split("\t") for l in tf)}
    return geom, summ, files


def num_faces(geom_row: dict) -> int:
    return int(geom_row["num_faces"])


def int_col(geom_row: dict, col: str) -> int:
    try:
        return int(float(geom_row.get(col, 0) or 0))
    except ValueError:
        return 0


def float_col(geom_row: dict, col: str) -> float:
    try:
        return float(geom_row.get(col, 0) or 0)
    except ValueError:
        return 0.0


def build_stratified_sample(geom, summ, files, seed: int, count50: int, count500: int):
    rng = random.Random(seed)
    eligible = sorted(k for k in summ if k in geom and k in files and num_faces(geom[k]) <= 200_000)

    buckets = {
        "clean": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000
            and all(summ[k][c] == "TRUE" for c in DEFECT_COLS + ["Single Component"])
        ],
        "open_or_nonmanifold": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000
            and (summ[k]["Closed"] == "FALSE" or summ[k]["Edge manifold"] == "FALSE" or summ[k]["Vertex manifold"] == "FALSE")
        ],
        "degenerate_or_dup": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000
            and (summ[k]["No degenerate faces"] == "FALSE" or summ[k]["No duplicated faces"] == "FALSE")
        ],
        "self_intersecting": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000 and int_col(geom[k], "num_self_intersections") > 0
        ],
        "not_pwn": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000 and summ[k]["PWN"] == "FALSE"
        ],
        "multi_component": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000 and summ[k]["Single Component"] == "FALSE"
        ],
        "high_tris": [k for k in eligible if 50_000 < num_faces(geom[k]) <= 200_000],
        "high_aspect_tri": [
            k for k in eligible
            if num_faces(geom[k]) <= 50_000 and float_col(geom[k], "max_aspect_ratio") > 1000.0
        ],
    }

    for pool in buckets.values():
        rng.shuffle(pool)

    # Round-robin across strata so sample_50 is balanced and sample_500 is a superset of sample_50.
    selected = []
    seen = set()
    order = list(buckets.keys())
    idx = {k: 0 for k in order}
    while len(selected) < count500:
        progressed = False
        for name in order:
            if len(selected) >= count500:
                break
            pool = buckets[name]
            while idx[name] < len(pool) and pool[idx[name]] in seen:
                idx[name] += 1
            if idx[name] < len(pool):
                kid = pool[idx[name]]
                idx[name] += 1
                seen.add(kid)
                selected.append((kid, files[kid], name))
                progressed = True
        if not progressed:
            break

    return selected[:count50], selected[:count500]


def build_random_sample(files, seed: int, count: int):
    """The first `count` models of one fixed random order of every file (no filter); a longer list starts with the shorter one."""
    order = sorted(files, key=int)
    random.Random(seed).shuffle(order)
    return [(k, files[k], "random") for k in order[:count]]


def web_eligible(uid: str, m: dict) -> bool:
    """License by or cc0, not age restricted, not animated (its rest pose is not the model), 1 to WEB_MAX_FACES faces by Sketchfab's count."""
    return bool(re.fullmatch(r"[0-9a-f]{32}", uid) and m.get("license") in ("by", "cc0") and not m.get("isAgeRestricted")
                and not m.get("animationCount") and 1 <= (m.get("faceCount") or 0) <= WEB_MAX_FACES)


def build_web_sample(seed: int, count: int):
    """`count` web models drawn from all 160 metadata shards, every eligible one equally likely; a longer list starts with the shorter one."""
    def shard(i):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "m.json.gz")
            fetch(f"{WEB_BASE}/metadata/000-{i:03d}.json.gz", path)
            with gzip.open(path) as f:
                meta = json.load(f)
        return len(meta), [(uid, f"glbs/000-{i:03d}/{uid}.glb", "web-" + m["license"]) for uid, m in meta.items() if web_eligible(uid, m)]

    with ThreadPoolExecutor(4) as ex:
        shards = list(ex.map(shard, range(160)))
    rows = sorted(r for _, s in shards for r in s)
    print(f"{len(rows)} of {sum(n for n, _ in shards)} web models are eligible.")
    random.Random(seed).shuffle(rows)
    return rows[:count]


def model_url(path: str) -> str:
    return f"{WEB_BASE}/{path}" if path.startswith("glbs/") else f"{BASE}/resolve/main/{path}"


def select(rows, first: int, count: int, shard: int, shards: int, ids=()):
    """Rows first..first+count-1 (count 0: to the end), or the rows of `ids`; every `shards`-th of them."""
    if ids:
        by_id = {r[0]: r for r in rows}
        unknown = [i for i in ids if i not in by_id]
        if unknown:
            raise SystemExit(f"not in the sample: {unknown[:5]}")
        return [by_id[i] for i in dict.fromkeys(ids)][shard::shards]
    rows = rows[first:first + count] if count > 0 else rows[first:]
    return rows[shard::shards]


def write_csv(path: str, rows) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as wf:
        wf.write("file_id,path,stratum\n")
        for fid, rpath, stratum in rows:
            wf.write(f"{fid},{rpath},{stratum}\n")


def main() -> int:
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=20261220)
    parser.add_argument("--count", type=int, default=50, help="Download first N models from sample (50 or 500).")
    parser.add_argument("--first", type=int, default=0, help="Skip that many models of the sample.")
    parser.add_argument("--ids", default="", help="Only these file IDs of the sample (comma or space separated).")
    parser.add_argument("--list-only", action="store_true", help="With --sample-csv: write the selection and stop.")
    parser.add_argument("--random-order", action="store_true", help="Write data/random_order.csv (every file, seed 20261222) and stop.")
    parser.add_argument("--web-order", action="store_true", help="Write data/web_random_order.csv (2000 web models, seed 20261222) and stop.")
    parser.add_argument("--metadata-only", action="store_true", help="Write sample CSVs without downloading meshes.")
    parser.add_argument("--sample-csv", help="Existing sample CSV (skips Hugging Face metadata fetch).")
    parser.add_argument("--shard", type=int, default=0, help="Zero-based shard index.")
    parser.add_argument("--shards", type=int, default=1, help="Total number of round-robin shards.")
    parser.add_argument("--out-dir", help="Destination directory for downloaded meshes.")
    parser.add_argument("--write-shard-csv", help="Optional path to write the selected shard CSV.")
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()

    data_dir = os.path.join(root, "data")
    meshes_dir = args.out_dir or os.path.join(data_dir, "meshes")

    if args.web_order:
        write_csv(os.path.join(data_dir, "web_random_order.csv"), build_web_sample(20261222, 2000))
        return 0

    if args.random_order:
        _, _, files = load_metadata(data_dir)
        out = os.path.join(data_dir, "random_order.csv")
        write_csv(out, build_random_sample(files, 20261222, len(files)))
        print(f"Wrote {out}: {len(files)} files.")
        return 0

    if args.sample_csv:
        with open(args.sample_csv, encoding="utf-8") as sf:
            rows = [(r["file_id"], r["path"], r["stratum"]) for r in csv.DictReader(sf)]
        target = select(rows, args.first, args.count, args.shard, args.shards, args.ids.replace(",", " ").split())
        if args.write_shard_csv:
            write_csv(args.write_shard_csv, target)
        if args.list_only:
            return 0
    else:
        geom, summ, files = load_metadata(data_dir)
        s50, s500 = build_stratified_sample(geom, summ, files, args.seed, 50, 500)
        write_csv(os.path.join(data_dir, "sample_50.csv"), s50)
        write_csv(os.path.join(data_dir, "sample_500.csv"), s500)
        print(f"Wrote sample_50.csv ({len(s50)} rows) and sample_500.csv ({len(s500)} rows).")
        if args.metadata_only:
            return 0
        target = select(s500, args.first, args.count, args.shard, args.shards)

    os.makedirs(meshes_dir, exist_ok=True)

    def dl(row):
        _, rpath, _ = row
        dst = os.path.join(meshes_dir, os.path.basename(rpath))
        fetch(model_url(rpath), dst)

    with ThreadPoolExecutor(args.workers) as ex:
        list(ex.map(dl, target))
    print(f"Downloaded {len(target)} meshes into {meshes_dir} (shard {args.shard}/{args.shards}).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
