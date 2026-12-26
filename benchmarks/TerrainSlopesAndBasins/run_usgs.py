#!/usr/bin/env python3
"""Random USGS 3DEP lidar ground for the slope and basin benchmark (run_terrain.py: same driver, judge, scenarios and verdicts).

  fetch  --data-dir D [--tiles 100] [--seed S]   draw the tiles, download their ground points, write one 81 x 81 patch each (1 m grid)
  run    --data-dir D --out rows.jsonl           canaries and planted checks first, then all scenarios on every tile, in three frames

The survey server of the committed NRW sample refuses cloud machines; the USGS lidar (public domain) is an open bucket of point clouds
(Entwine, LAZ). A draw is a dataset of the sorted list, then a random way down its octree to a cell of at most 700 m, then the 80 m
around the cell's middle. It is dropped if less than half of the 1 m squares have a ground point (water, dense buildings) and the next
one is drawn, so the sample is random ground, not hand-picked. Squares without a point get the mean of their neighbours.
The true place is not kept: the patch is put at map coordinates drawn from the seed. The rows hold no geometry and no names.
"""
import argparse, concurrent.futures, hashlib, io, json, math, os, random, re, sys, urllib.parse, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_terrain as R  # noqa: E402

BASE = "https://usgs-lidar-public.s3.amazonaws.com/"
SEED_USGS = 2026122604
CELLS = R.PATCH_CELLS
MERCATOR_RADIUS = 6378137.0


def get(path):
    error = None
    for _ in range(4):
        try:
            with urllib.request.urlopen(BASE + path, timeout=60) as r:
                return r.read()
        except Exception as e:  # noqa: BLE001 (retried, then raised)
            error = e
    raise error


def datasets():
    names, token = [], ""
    while True:
        page = get("?list-type=2&delimiter=/" + ("&continuation-token=" + urllib.parse.quote(token, safe="") if token else "")).decode()
        names += re.findall(r"<Prefix>([^<]+)/</Prefix>", page)
        more = re.search(r"<NextContinuationToken>([^<]+)<", page)
        if not more:
            return sorted(names)
        token = more.group(1)


def children(key):
    d, x, y, z = key
    return [(d + 1, 2 * x + (i & 1), 2 * y + (i >> 1 & 1), 2 * z + (i >> 2)) for i in range(8)]


class Cloud:
    def __init__(self, name):
        self.name = name
        self.bounds = json.loads(get(name + "/ept.json"))["bounds"]
        self.width = self.bounds[3] - self.bounds[0]
        self.nodes = json.loads(get(name + "/ept-hierarchy/0-0-0-0.json"))

    def count(self, key):
        s = "-".join(map(str, key))
        n = self.nodes.get(s, 0)
        if n == -1:  # (its counts are in a file of its own)
            self.nodes.update(json.loads(get(f"{self.name}/ept-hierarchy/{s}.json")))
            n = self.nodes[s]
        return n

    def random_middle(self, rng):
        key = (0, 0, 0, 0)
        while self.width / 2 ** key[0] > 700:
            below = [c for c in children(key) if self.count(c) > 0]
            if not below:
                return None
            key = rng.choice(below)
        s = self.width / 2 ** key[0]
        return self.bounds[0] + (key[1] + 0.5) * s, self.bounds[1] + (key[2] + 0.5) * s

    def ground(self, x, y, half):
        import laspy
        import numpy as np
        todo, keep = [(0, 0, 0, 0)], []
        while todo:
            key = todo.pop()
            s = self.width / 2 ** key[0]
            x0, y0 = self.bounds[0] + key[1] * s, self.bounds[1] + key[2] * s
            if x0 > x + half or x0 + s < x - half or y0 > y + half or y0 + s < y - half or self.count(key) <= 0:
                continue
            keep.append(key)
            todo += children(key)
        if len(keep) > 400:
            return None

        def read(key):
            las = laspy.read(io.BytesIO(get(f"{self.name}/ept-data/{'-'.join(map(str, key))}.laz")))
            px, py = np.asarray(las.x), np.asarray(las.y)
            m = (abs(px - x) <= half) & (abs(py - y) <= half) & (np.asarray(las.classification) == 2)
            return np.c_[px[m], py[m], np.asarray(las.z)[m]]

        with concurrent.futures.ThreadPoolExecutor(8) as pool:
            return np.concatenate(list(pool.map(read, sorted(keep))))


def grid(points, x, y, scale):
    """mean height per 1 m square; None if less than half of the squares have a point"""
    import numpy as np
    n = CELLS + 1
    i = np.floor((points[:, 0] - x) * scale + n / 2).astype(int)
    j = np.floor((points[:, 1] - y) * scale + n / 2).astype(int)
    m = (i >= 0) & (i < n) & (j >= 0) & (j < n)
    total, count = np.zeros((n, n)), np.zeros((n, n))
    np.add.at(total, (j[m], i[m]), points[m, 2])
    np.add.at(count, (j[m], i[m]), 1)
    if (count > 0).mean() < 0.5:
        return None
    z = np.where(count > 0, total / np.maximum(count, 1), np.nan)
    while np.isnan(z).any():
        p = np.pad(z, 1, constant_values=np.nan)
        around = np.stack([p[:-2, 1:-1], p[2:, 1:-1], p[1:-1, :-2], p[1:-1, 2:]])
        known = (~np.isnan(around)).sum(0)
        z = np.where(np.isnan(z) & (known > 0), np.nansum(around, 0) / np.maximum(known, 1), z)
    return np.round(z, 3)


def draw(names, seed, index):
    """tile number index of the sample: its own random numbers, so that a failed download changes no other tile"""
    rng = random.Random(seed * 1000 + index)
    dropped = []
    for _ in range(60):
        name = rng.choice(names)
        try:
            cloud = Cloud(name)
            middle = cloud.random_middle(rng)
            if middle is None:
                dropped.append("hole")
                continue
            x, y = middle
            scale = 1 / math.cosh(y / MERCATOR_RADIUS)  # (web Mercator to metres on the ground)
            points = cloud.ground(x, y, 0.55 * CELLS / scale)
            z = grid(points, x, y, scale) if points is not None and len(points) > 0 else None
            if z is None:
                dropped.append("few ground points")
                continue
        except (OSError, KeyError, ValueError) as e:
            dropped.append(type(e).__name__)
            continue
        rows = [[float(v) for v in row] for row in z]
        return {
            "z_rows": rows, "step": 1.0,
            "x0": 300000.5 + rng.randrange(400000), "y0": 5600000.5 + rng.randrange(50000),
            "sha256": hashlib.sha256(json.dumps(rows).encode()).hexdigest(), "dropped": dropped,
        }
    raise RuntimeError(f"tile {index}: no ground in 60 draws: {dropped}")


def cmd_fetch(args):
    os.makedirs(os.path.join(args.data_dir, "tiles"), exist_ok=True)
    names = datasets()
    print(f"datasets {len(names)}, sha256 of the sorted names {hashlib.sha256(chr(10).join(names).encode()).hexdigest()}, seed {args.seed}")
    everything, dropped = hashlib.sha256(), {}
    cases = []
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        for index, patch in enumerate(pool.map(lambda i: draw(names, args.seed, i), range(args.tiles))):
            with open(os.path.join(args.data_dir, "tiles", f"usgs_{index}.json"), "w", encoding="utf-8") as f:
                json.dump(patch, f)
            everything.update(patch["sha256"].encode())
            for d in patch["dropped"]:
                dropped[d] = dropped.get(d, 0) + 1
            for split, kind, step, local in (("main", "real_utm", 0.0, True), ("stress", "quantized_flat", 0.25, True), ("pilot", "raw_utm", 0.0, False)):
                cases.append({"idx": index, "split": split, "kind": kind, "tile_name": f"usgs_{index}.json", "quantize_step": step, "local_frame": local})
    with open(os.path.join(args.data_dir, "cases_terrain.jsonl"), "w", encoding="utf-8") as f:
        f.writelines(json.dumps(c) + "\n" for c in cases)
    print(f"tiles {args.tiles}, draws dropped {dropped}, sha256 of all heights {everything.hexdigest()}")
    return 0


def load_patch(path, _cells, step):
    with open(path, encoding="utf-8") as f:
        patch = json.load(f)
    if step > 0:
        patch["z_rows"] = [[round(z / step) * step for z in row] for row in patch["z_rows"]]
    return patch, ""


def cmd_run(args):
    R.load_geotiff_patch = load_patch
    R._load_sample_manifest = lambda *_: None
    parts = []
    frames = (("main", "map coordinates with LocalFrame"), ("stress", "the same, heights in steps of 0.25 m"), ("pilot", "map coordinates without LocalFrame"))
    for k, (split, frame) in enumerate(frames):
        parts.append(f"{args.out}.{split}")
        argv = ["run", "--data-dir", args.data_dir, "--split", split, "--out", parts[-1]]
        code = R.main(argv + (["--skip-canary"] if k > 0 else []))
        if code:
            return code
        print(f"\n## {split}: {frame}")
        R.main(["report", "--rows", parts[-1]])
    with open(args.out, "w", encoding="utf-8") as out:
        for p in parts:
            with open(p, encoding="utf-8") as f:
                out.write(f.read())
            os.remove(p)
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fetch")
    f.add_argument("--data-dir", required=True)
    f.add_argument("--tiles", type=int, default=100)
    f.add_argument("--seed", type=int, default=SEED_USGS)
    r = sub.add_parser("run")
    r.add_argument("--data-dir", required=True)
    r.add_argument("--out", required=True)
    args = p.parse_args(argv)
    return cmd_fetch(args) if args.cmd == "fetch" else cmd_run(args)


if __name__ == "__main__":
    sys.exit(main())
