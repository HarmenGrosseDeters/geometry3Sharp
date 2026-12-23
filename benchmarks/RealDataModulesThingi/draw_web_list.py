#!/usr/bin/env python3
"""Writes objaverse_all_shards.csv: the random list of web models that the sampling scripts draw from (IDs only, no names and no models).

Objaverse 1.0 at the pinned revision, all 160 metadata shards: licence by or cc0, not animated, not age restricted, 100 to 1,000,000 faces
(Sketchfab's count); every usable object is equally likely. A job that samples reads this file and no metadata shard: 160 requests per job and shard are more
than huggingface answers without a token (HTTP 429). Run again only to make the list longer: the first rows stay the same.
    python3 -I draw_web_list.py [rows]
"""
import csv, gzip, json, os, re, sys, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scanned_sets as ss

REVISION = "556637099bf4fa79ea7b239d0d9c328b8a2e9ac8"      # (as fetch_objaverse.py)
SEED = 20261223
ROWS = 6000

def read(url):
    for wait in (30, 60, 120, 240, 300, None):
        try:
            with urllib.request.urlopen(url, timeout=120) as r:
                return json.loads(gzip.decompress(r.read()))
        except OSError:
            if wait is None:
                raise
            time.sleep(wait)

def main(rows):
    base = f"https://huggingface.co/datasets/allenai/objaverse/resolve/{REVISION}"
    paths = read(f"{base}/object-paths.json.gz")
    usable = {}
    for shard in ss.ALL_SHARDS:
        meta = read(f"{base}/metadata/{shard}.json.gz")
        for uid, (path, faces) in ss.select_objaverse(meta, paths, 100, 1000000).items():
            if not meta[uid].get("isAgeRestricted") and path == f"glbs/{shard}/{uid}.glb":
                usable[uid] = (shard, meta[uid]["license"], faces)
    with open(ss.WEB_LIST, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["uid", "shard", "license", "faces"])
        for uid in ss.seeded(usable, SEED)[:rows]:
            w.writerow([uid, *usable[uid]])
    print(f"{min(rows, len(usable))} of {len(usable)} usable objects written to {ss.WEB_LIST}")

if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else ROWS)
