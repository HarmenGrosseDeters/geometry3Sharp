#!/usr/bin/env python3
"""
Fetch candidate Thingi10K meshes (strictly outside the repository) for the
pre-registered MeshConvexDecomposition benchmark (issue #3084).

Nothing of the Thingi10K meshes is stored in the repository; this script
downloads metadata and selected candidate meshes into an external cache dir.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
DATA_HELPER_DIR = os.path.join(REPO_ROOT, "benchmarks", "BooleanComparison", "data")
sys.path.insert(0, DATA_HELPER_DIR)

import thingi_pairs as tp  # noqa: E402

DEFAULT_SEED = 3084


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
            "pass a directory outside the workspace."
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


def main():
    ap = argparse.ArgumentParser(description="Fetch clean-candidate Thingi10K meshes for ACD benchmark (#3084).")
    ap.add_argument("--data-dir", required=True, help="External cache directory (must be outside repo).")
    ap.add_argument("--seed", type=int, default=DEFAULT_SEED, help="SplitMix64 seed (default: 3084).")
    ap.add_argument("--tiny", type=int, default=60, help="Count of <=200-tri candidates (helps find convex controls).")
    ap.add_argument("--small", type=int, default=160, help="Count of 201..2000-tri candidates (Stratum A).")
    ap.add_argument("--med", type=int, default=85, help="Count of 2001..10000-tri candidates (Stratum B).")
    ap.add_argument("--large", type=int, default=35, help="Count of 10001..30000-tri candidates (Stratum C).")
    ap.add_argument("--jobs", type=int, default=8, help="Concurrent downloads (default: 8).")
    args = ap.parse_args()

    ensure_outside_repository(args.data_dir)
    os.makedirs(args.data_dir, exist_ok=True)
    meshes_dir = os.path.join(args.data_dir, "meshes")
    os.makedirs(meshes_dir, exist_ok=True)

    print("Fetching Thingi10K metadata and raw file list...")
    for f in ("geometry_data.csv", "input_summary.csv"):
        tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/{f}", os.path.join(args.data_dir, f))
    files = tp.file_list(args.data_dir)

    g = {r["file_id"]: r for r in csv.DictReader(open(os.path.join(args.data_dir, "geometry_data.csv")))}
    s = {r["ID"]: r for r in csv.DictReader(open(os.path.join(args.data_dir, "input_summary.csv")))}

    tiny_pool, small_pool, med_pool, large_pool = [], [], [], []
    for k in sorted(s, key=lambda x: int(x) if x.isdigit() else 0):
        if k not in g or k not in files:
            continue
        if not all(s[k][c] == "TRUE" for c in tp.CATEGORIES):
            continue
        if g[k]["num_self_intersections"] != "0":
            continue
        tris = int(g[k]["num_faces"])
        if tris < 4 or tris > 30000:
            continue
        if tris <= 200:
            tiny_pool.append((k, tris))
        elif tris <= 2000:
            small_pool.append((k, tris))
        elif tris <= 10000:
            med_pool.append((k, tris))
        else:
            large_pool.append((k, tris))

    print(
        f"Metadata clean pools (4..30k tris): "
        f"tiny={len(tiny_pool)}, small={len(small_pool)}, med={len(med_pool)}, large={len(large_pool)}"
    )

    rng = tp.SplitMix64(args.seed)
    tiny_pick = shuffle_splitmix(tiny_pool, rng)[: args.tiny]
    small_pick = shuffle_splitmix(small_pool, rng)[: args.small]
    med_pick = shuffle_splitmix(med_pool, rng)[: args.med]
    large_pick = shuffle_splitmix(large_pool, rng)[: args.large]

    selected = tiny_pick + small_pick + med_pick + large_pick
    todo = []
    cached = 0
    for mid, tris in selected:
        if find_cached_mesh(meshes_dir, mid) is not None:
            cached += 1
            continue
        rel = files[mid]
        dst = os.path.join(meshes_dir, os.path.basename(rel))
        todo.append((mid, tris, f"{tp.BASE}/resolve/main/{rel}", dst))

    print(f"Selected={len(selected)}, already_cached={cached}, to_fetch={len(todo)}")
    if not todo:
        return

    def _get(item):
        mid, tris, url, dst = item
        tp.fetch_file(url, dst)
        return mid

    failed = []
    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(_get, item): item for item in todo}
        done = 0
        for fut in as_completed(futs):
            item = futs[fut]
            try:
                fut.result()
            except Exception as e:
                failed.append((item[0], str(e)))
            done += 1
            if done % 25 == 0 or done == len(todo):
                print(f"  fetched {done}/{len(todo)} (failed={len(failed)})", flush=True)

    if failed:
        print(f"WARNING: {len(failed)} downloads failed; first 5: {failed[:5]}", file=sys.stderr)


if __name__ == "__main__":
    main()
