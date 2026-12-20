#!/usr/bin/env python3
"""Fetch HexMe (Zenodo 6642020) and 100 clean Thingi10K meshes into an external cache directory.

Refuses any cache path inside the geometry3Sharp git repository so no mesh files are ever committed.
Records SHA-256 manifests for reproducibility.
"""
import argparse
import csv
import hashlib
import json
import os
import pathlib
import random
import re
import sys
import urllib.request
import zipfile

ZENODO_HEXME_ZIP = "https://zenodo.org/api/records/6642020/files/hexme.zip/content"
THINGI_TREE_API = "https://huggingface.co/api/datasets/Thingi10K/Thingi10K/tree/main/raw_meshes?limit=1000"
THINGI_RAW_BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/"
DEFAULT_CACHE = os.path.expanduser("~/.cache/g3_hex_spike")


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def ensure_outside_repo(cache_dir: pathlib.Path, repo_root: pathlib.Path) -> None:
    resolved_cache = cache_dir.resolve()
    resolved_repo = repo_root.resolve()
    try:
        resolved_cache.relative_to(resolved_repo)
        sys.exit(f"ERROR: cache dir '{resolved_cache}' is inside repo '{resolved_repo}'. Refusing.")
    except ValueError:
        pass


def fetch_hexme(cache_dir: pathlib.Path) -> None:
    out_dir = cache_dir / "hexme"
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.json"
    if manifest_path.exists():
        print(f"HexMe already cached at {out_dir} ({manifest_path.name} exists).")
        return

    zip_path = out_dir / "hexme.zip"
    if not zip_path.exists():
        print(f"Downloading HexMe from Zenodo 6642020 to {zip_path} (~1.56 GB)...")
        req = urllib.request.Request(ZENODO_HEXME_ZIP, headers={"User-Agent": "g3-hex-spike/0.1"})
        with urllib.request.urlopen(req, timeout=300) as resp, zip_path.open("wb") as out:
            total = int(resp.headers.get("Content-Length", "0"))
            done = 0
            last_pct = -1
            while True:
                buf = resp.read(1 << 20)
                if not buf:
                    break
                out.write(buf)
                done += len(buf)
                if total > 0:
                    pct = int(done * 100 / total)
                    if pct >= last_pct + 10:
                        print(f"  {pct}% ({done / 1e6:.0f} / {total / 1e6:.0f} MB)", flush=True)
                        last_pct = pct

    print("Extracting c and u .vtk files (skipping b files)...")
    vtk_dir = out_dir / "vtk"
    vtk_dir.mkdir(parents=True, exist_ok=True)
    extracted = []
    with zipfile.ZipFile(zip_path, "r") as zf:
        for info in zf.infolist():
            name = info.filename
            if not name.lower().endswith(".vtk"):
                continue
            parts = pathlib.PurePosixPath(name).parts
            # Keep only c and u variants; skip b (background/coarse) variants
            stem = pathlib.PurePosixPath(name).name
            if re.search(r"([/_-])b([/_.-]|$)", name, re.I) and "c" not in stem.lower() and "u" not in stem.lower():
                continue
            # Safer check: skip if any path component is exactly 'b' or ends with '_b.vtk'
            if any(p.lower() == "b" for p in parts[:-1]) or stem.lower().endswith("_b.vtk"):
                continue
            target = vtk_dir / name.lstrip("/")
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(info, "r") as src, target.open("wb") as dst:
                while True:
                    chunk = src.read(1 << 20)
                    if not chunk:
                        break
                    dst.write(chunk)
            extracted.append({"path": str(target.relative_to(out_dir)), "size": info.file_size, "sha256": sha256_file(target)})

    manifest_path.write_text(json.dumps({"source": ZENODO_HEXME_ZIP, "files": extracted}, indent=2))
    print(f"HexMe manifest written: {len(extracted)} .vtk files extracted.")


def list_thingi_files() -> dict:
    """List raw_meshes/{id}.* via HuggingFace paginated tree API."""
    url = THINGI_TREE_API
    id_to_name = {}
    while url:
        req = urllib.request.Request(url, headers={"User-Agent": "g3-hex-spike/0.1"})
        with urllib.request.urlopen(req, timeout=60) as resp:
            items = json.loads(resp.read().decode("utf-8"))
            link = resp.headers.get("Link", "")
        for it in items:
            p = it.get("path", "")
            if p.startswith("raw_meshes/"):
                fn = p.split("/", 1)[1]
                stem = fn.split(".", 1)[0]
                if stem.isdigit():
                    id_to_name[stem] = fn
        m = re.search(r'<([^>]+)>;\s*rel="next"', link)
        url = m.group(1) if m else None
    return id_to_name


def fetch_thingi(cache_dir: pathlib.Path, repo_root: pathlib.Path, seed: int = 42) -> None:
    out_dir = cache_dir / "thingi10k"
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.json"
    if manifest_path.exists():
        print(f"Thingi10K subset already cached at {out_dir} ({manifest_path.name} exists).")
        return

    clean_csv = repo_root / "benchmarks/BooleanComparison/thingi-pairs/clean_models.csv"
    if not clean_csv.exists():
        sys.exit(f"ERROR: missing {clean_csv}")

    small, medium, large = [], [], []
    with clean_csv.open("r", encoding="utf-8") as f:
        for row in csv.reader(f):
            if not row or row[0].startswith("#") or not row[0].strip().isdigit():
                continue
            mid = row[0].strip()
            tris = int(row[1].strip())
            if tris <= 5000:
                small.append((mid, tris))
            elif tris <= 25000:
                medium.append((mid, tris))
            elif tris <= 100000:
                large.append((mid, tris))

    rng = random.Random(seed)
    rng.shuffle(small)
    rng.shuffle(medium)
    rng.shuffle(large)
    selected = sorted(small[:40] + medium[:40] + large[:20], key=lambda x: (x[1], int(x[0])))
    print(f"Selected {len(selected)} Thingi10K models (seed={seed}): "
          f"<=5k: {min(40, len(small))}, 5k-25k: {min(40, len(medium))}, 25k-100k: {min(20, len(large))}")

    print("Listing Thingi10K raw_meshes filenames from HuggingFace...")
    id_to_name = list_thingi_files()
    print(f"Found {len(id_to_name)} entries in raw_meshes.")

    mesh_dir = out_dir / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    manifest_items = []
    for idx, (mid, tris) in enumerate(selected, 1):
        fn = id_to_name.get(mid)
        if not fn:
            print(f"  [{idx}/{len(selected)}] MISSING {mid} in raw_meshes")
            continue
        dst = mesh_dir / fn
        if not dst.exists():
            url = THINGI_RAW_BASE + fn
            req = urllib.request.Request(url, headers={"User-Agent": "g3-hex-spike/0.1"})
            with urllib.request.urlopen(req, timeout=60) as resp:
                dst.write_bytes(resp.read())
        manifest_items.append({
            "id": mid,
            "tris": tris,
            "file": fn,
            "size": dst.stat().st_size,
            "sha256": sha256_file(dst),
        })
        if idx % 20 == 0 or idx == len(selected):
            print(f"  Downloaded {idx}/{len(selected)}", flush=True)

    manifest_path.write_text(json.dumps({"seed": seed, "files": manifest_items}, indent=2))
    print(f"Thingi10K manifest written: {len(manifest_items)} meshes.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache-dir", default=DEFAULT_CACHE)
    ap.add_argument("--only", choices=["all", "hexme", "thingi"], default="all")
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    repo_root = pathlib.Path(__file__).resolve().parents[2]
    cache_dir = pathlib.Path(args.cache_dir).expanduser()
    ensure_outside_repo(cache_dir, repo_root)
    cache_dir.mkdir(parents=True, exist_ok=True)

    if args.only in ("all", "hexme"):
        fetch_hexme(cache_dir)
    if args.only in ("all", "thingi"):
        fetch_thingi(cache_dir, repo_root, seed=args.seed)


if __name__ == "__main__":
    main()
