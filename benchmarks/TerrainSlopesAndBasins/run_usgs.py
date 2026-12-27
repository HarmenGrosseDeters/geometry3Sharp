#!/usr/bin/env python3
"""Random USGS 3DEP lidar ground for the slope and basin benchmark (run_terrain.py: same driver, judge, scenarios and verdicts).

  fetch  --data-dir D [--tiles 100] [--seed S]   draw the tiles, download their ground points, write one patch each (1 m grid)
  run    --data-dir D --out rows.jsonl           canaries and planted checks first, then all scenarios on every tile, in three frames

Half of the tiles are the group `random`: random ground, which is mostly flat (median relief 2 to 5 m). The other half are the group `steep`: random
among the ground with at least STEEP_RELIEF metres between the lowest and highest point of its middle 80 m. Steep patches are 240 m wide, as a slope that runs
up or down a hillside leaves 80 m of ground. Their rates are reported apart, never as one number.

The survey server of the committed NRW sample refuses cloud machines; the USGS lidar (public domain) is an open bucket of point clouds
(Entwine, LAZ). A draw is a dataset of the sorted list, then a random way down its octree to a cell of at most 700 m, then the ground
around the cell's middle. It is dropped if less than half of the 1 m squares have a ground point (water, dense buildings) and the next
one is drawn, so the sample is random ground, not hand-picked. Squares without a point get the mean of their neighbours.
A download that fails ends the run: another tile in its place would be another sample.
The true place is not kept: the patch is put at map coordinates drawn from the seed. The rows hold no geometry and no names.
"""
import argparse, concurrent.futures, hashlib, http.client, io, json, math, os, random, re, sys, time, urllib.error, urllib.parse, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_terrain as R  # noqa: E402

BASE = "https://usgs-lidar-public.s3.amazonaws.com/"
SEED_USGS = 2026122604
STEEP_RELIEF = 15.0  # metres over the middle 80 m of a patch (set on 2026-12-26, before the first run)
GROUPS = ("random", "steep")
WAITS = (2, 5, 15, 40)  # seconds between the tries of a download
CELLS = {"random": R.PATCH_CELLS, "steep": 3 * R.PATCH_CELLS}
FRAMES = (  # (split and kind of run_terrain.py, height step, LocalFrame)
    ("main", "real_utm", 0.0, True, "map coordinates with LocalFrame"),
    ("stress", "quantized_flat", 0.25, True, "the same, heights in steps of 0.25 m"),
    ("pilot", "raw_utm", 0.0, False, "map coordinates without LocalFrame"),
)
MERCATOR_RADIUS = 6378137.0


class Missing(Exception):
    """the bucket says that there is no such file: a property of the data, not of the network"""


def get(path):
    for wait in WAITS + (None,):
        try:
            with urllib.request.urlopen(BASE + path, timeout=60) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            if e.code in (403, 404):
                raise Missing(path) from None
            error = e
        except (OSError, http.client.HTTPException) as e:
            error = e
        if wait is None:
            raise RuntimeError(f"download failed {len(WAITS) + 1} times ({type(error).__name__}): the run ends, as another tile would be another sample")
        time.sleep(wait)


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


class Dropped(Exception):
    pass


class Cloud:
    def __init__(self, name):
        self.name = name
        self.bounds = json.loads(get(name + "/ept.json"))["bounds"]
        self.width = self.bounds[3] - self.bounds[0]
        self.nodes = json.loads(get(name + "/ept-hierarchy/0-0-0-0.json"))
        if not self.nodes:  # (some data sets hold the word null there)
            raise Dropped("no list of files")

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
            raise Dropped("more than 400 files")

        def read(key):
            las = laspy.read(io.BytesIO(get(f"{self.name}/ept-data/{'-'.join(map(str, key))}.laz")))
            px, py = np.asarray(las.x), np.asarray(las.y)
            m = (abs(px - x) <= half) & (abs(py - y) <= half) & (np.asarray(las.classification) == 2)
            return np.c_[px[m], py[m], np.asarray(las.z)[m]]

        with concurrent.futures.ThreadPoolExecutor(8) as pool:
            return np.concatenate(list(pool.map(read, sorted(keep))))


def grid(points, x, y, scale, cells):
    """mean height per 1 m square; None if less than half of the squares have a point"""
    import numpy as np
    n = cells + 1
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


def patch_at(name, rng, cells):
    cloud = Cloud(name)
    middle = cloud.random_middle(rng)
    if middle is None:
        raise Dropped("hole")
    x, y = middle
    scale = 1 / math.cosh(y / MERCATOR_RADIUS)  # (web Mercator to metres on the ground)
    points = cloud.ground(x, y, 0.55 * cells / scale)
    if len(points) == 0:
        raise Dropped("no point classified as ground")
    z = grid(points, x, y, scale, cells)
    if z is None:
        raise Dropped("ground points in less than half of the squares")
    return z


def relief(z):
    """of the middle 80 m"""
    k = (len(z) - 1 - R.PATCH_CELLS) // 2
    middle = z[k:len(z) - k, k:len(z) - k]
    return float(middle.max() - middle.min())


def draw(names, seed, group, index):
    """tile number index of a group: its own random numbers, so that no other tile depends on it"""
    rng = random.Random((seed * 10 + GROUPS.index(group)) * 1000 + index)
    dropped = []
    for _ in range(600):
        name = rng.choice(names)
        try:
            z = patch_at(name, rng, CELLS[group])
            if group == "steep" and relief(z) < STEEP_RELIEF:
                raise Dropped("less relief than the limit")
        except Dropped as e:
            dropped.append(str(e))
            continue
        except Missing:
            dropped.append("no such file")
            continue
        rows = [[float(v) for v in row] for row in z]
        return {
            "z_rows": rows, "step": 1.0, "relief": relief(z),
            "x0": 300000.5 + rng.randrange(400000), "y0": 5600000.5 + rng.randrange(50000),
            "sha256": hashlib.sha256(json.dumps(rows).encode()).hexdigest(), "dropped": dropped,
        }
    raise RuntimeError(f"{group} tile {index}: nothing in 600 draws")


def cmd_fetch(args):
    if args.tiles < 2 or args.tiles % 2:
        raise SystemExit("--tiles: an even number, half of it for each group")
    names = datasets()
    print(f"datasets {len(names)}, sha256 of the sorted names {hashlib.sha256(chr(10).join(names).encode()).hexdigest()}, seed {args.seed}")
    for group in GROUPS:
        folder = os.path.join(args.data_dir, group)
        os.makedirs(os.path.join(folder, "tiles"), exist_ok=True)
        heights, dropped, reliefs, cases = hashlib.sha256(), {}, [], []
        with concurrent.futures.ThreadPoolExecutor(8) as pool:
            for index, patch in enumerate(pool.map(lambda i: draw(names, args.seed, group, i), range(args.tiles // 2))):
                name = f"usgs_{group}_{index}.json"
                with open(os.path.join(folder, "tiles", name), "w", encoding="utf-8") as f:
                    json.dump(patch, f)
                heights.update(patch["sha256"].encode())
                reliefs.append(patch["relief"])
                for d in patch["dropped"]:
                    dropped[d] = dropped.get(d, 0) + 1
                for split, kind, step, local, _ in FRAMES:
                    cases.append({"idx": index, "split": split, "kind": kind, "tile_name": name, "quantize_step": step, "local_frame": local})
        with open(os.path.join(folder, "cases_terrain.jsonl"), "w", encoding="utf-8") as f:
            f.writelines(json.dumps(c) + "\n" for c in cases)
        reliefs.sort()
        n = len(reliefs)
        print(f"{group}: tiles {n}, relief {reliefs[0]:.1f} to {reliefs[-1]:.1f} m, median {(reliefs[(n - 1) // 2] + reliefs[n // 2]) / 2:.1f} m, "
              f"draws dropped {dropped}, sha256 of all heights {heights.hexdigest()}")
    return 0


def load_patch(path, _cells, step):
    with open(path, encoding="utf-8") as f:
        patch = json.load(f)
    if step > 0:
        patch["z_rows"] = [[round(z / step) * step for z in row] for row in patch["z_rows"]]
    return patch, ""


def rates(path):
    """per scenario: right results of the designs that the ground can hold. NoDaylight is the right answer where the ordered slope leaves the patch, which the
    judge checks by itself (nodaylight_genuine); it says nothing about building, so it is counted apart"""
    with open(path, encoding="utf-8") as f:
        rows = [json.loads(line) for line in f]
    lines = ["Rates without the slopes that leave the patch (NoDaylight, confirmed by the judge):"]
    for mode in R.ALL_MODES:
        of_mode = [r for r in rows if r["mode"] == mode]
        leaves = sum(1 for r in of_mode if r.get("nodaylight_genuine") is True)
        right, n = sum(1 for r in of_mode if r["verdict"] == "right"), len(of_mode) - leaves
        low, high = R.wilson_ci(right, n)
        lines.append(f"  {mode}: {right} of {n} right" + (f" ({100 * low:.1f} to {100 * high:.1f} %)" if n else "") + f", {leaves} leave the patch")
    return "\n".join(lines)


def cmd_run(args):
    R.load_geotiff_patch = load_patch
    R._load_sample_manifest = lambda *_: None
    parts = []
    for group in GROUPS:
        for split, _, _, _, frame in FRAMES:
            part = f"{args.out}.{group}.{split}"
            argv = ["run", "--data-dir", os.path.join(args.data_dir, group), "--split", split, "--out", part]
            code = R.main(argv + (["--skip-canary"] if parts else []))
            if code:
                return code
            parts.append(part)
            print(f"\n## Group {group}" + (f" (relief of at least {STEEP_RELIEF:.0f} m)" if group == "steep" else "") + f", {frame}")
            R.main(["report", "--rows", part])
            print("\n" + rates(part))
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
