#!/usr/bin/env python3
"""Fetch a reproducible seeded 50-model closed manifold Thingi10K subset outside the repo.

Usage:
    python3 fetch_thingi_subset.py --out-dir <out-dir> --count 50 --seed 20261214
"""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import random
import re
import time
import urllib.request

BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K"


def fetch_file(url: str, dest: Path) -> None:
    if dest.exists() and dest.stat().st_size > 0:
        return
    tmp = dest.with_suffix(dest.suffix + ".part")
    for attempt in range(5):
        try:
            with urllib.request.urlopen(url, timeout=120) as resp, open(tmp, "wb") as out:
                while chunk := resp.read(1 << 20):
                    out.write(chunk)
            os.replace(tmp, dest)
            return
        except Exception:
            if attempt == 4:
                raise
            time.sleep(2 ** attempt * 2)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--count", type=int, default=50)
    parser.add_argument("--seed", type=int, default=20261214)
    parser.add_argument("--min-faces", type=int, default=1000)
    parser.add_argument("--max-faces", type=int, default=15000)
    args = parser.parse_args()

    out_dir = args.out_dir.resolve()
    meta_dir = out_dir / "metadata"
    mesh_dir = out_dir / "meshes"
    meta_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir.mkdir(parents=True, exist_ok=True)

    for fname in ("geometry_data.csv", "input_summary.csv"):
        fetch_file(f"{BASE}/resolve/main/metadata/{fname}", meta_dir / fname)

    tsv_path = meta_dir / "raw_files.tsv"
    if not tsv_path.exists():
        url = f"{BASE.replace('/datasets/', '/api/datasets/')}/tree/main/raw_meshes?limit=1000"
        rows = []
        while url:
            with urllib.request.urlopen(url, timeout=120) as r:
                rows.extend((x["path"], x["size"]) for x in json.load(r))
                link = r.headers.get("Link") or ""
                m = re.search(r'<([^>]+)>;\s*rel="next"', link)
                url = m.group(1) if m else None
        tsv_path.write_text("".join(f"{p}\t{s}\n" for p, s in rows), encoding="utf-8")

    with open(meta_dir / "geometry_data.csv", encoding="utf-8") as fh:
        geom = {r["file_id"]: r for r in csv.DictReader(fh)}
    with open(meta_dir / "input_summary.csv", encoding="utf-8") as fh:
        summ = {r["ID"]: r for r in csv.DictReader(fh)}
    stl_files = {}
    for line in tsv_path.read_text(encoding="utf-8").splitlines():
        path = line.split("\t")[0]
        if path.lower().endswith(".stl"):
            fid = path.split("/")[1].split(".")[0]
            stl_files[fid] = path

    clean_cats = [
        "Closed",
        "Edge manifold",
        "Vertex manifold",
        "No degenerate faces",
        "No duplicated faces",
        "PWN",
        "Single Component",
    ]
    pool = sorted(
        k for k in summ
        if k in geom and k in stl_files
        and args.min_faces <= int(geom[k]["num_faces"]) <= args.max_faces
        and all(summ[k][c] == "TRUE" for c in clean_cats)
    )
    if len(pool) < args.count:
        raise RuntimeError(f"Only {len(pool)} matching Thingi10K STL models found, requested {args.count}")

    rng = random.Random(args.seed)
    chosen = sorted(rng.sample(pool, args.count), key=int)

    manifest = meta_dir / "selection.csv"
    with open(manifest, "w", encoding="utf-8") as fh:
        fh.write("file_id,path,num_faces\n")
        for fid in chosen:
            fh.write(f"{fid},{stl_files[fid]},{geom[fid]['num_faces']}\n")

    with ThreadPoolExecutor(max_workers=8) as ex:
        list(
            ex.map(
                lambda fid: fetch_file(
                    f"{BASE}/resolve/main/{stl_files[fid]}",
                    mesh_dir / os.path.basename(stl_files[fid]),
                ),
                chosen,
            )
        )
    print(f"Fetched {len(chosen)} closed manifold Thingi10K STLs into {mesh_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
