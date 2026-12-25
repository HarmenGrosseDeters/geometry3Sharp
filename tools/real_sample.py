#!/usr/bin/env python3
"""Seeded real-data sample for .github/workflows/real-data-run.yml: USGS 3DEP elevation windows and Thingi10K meshes.

    python3 tools/real_sample.py --out <dir outside the repository> [--usgs N] [--thingi N] [--seed S] [--window W] [--max-tris T]

The sample is a function of the arguments (SplitMix64), so a run can be repeated. Exactly the requested number of files is written or the
command fails. Nothing fetched is committed or published; the caller deletes the folder.

  usgs_<i>_<tile>_<region>_t<row>_<col>[_roundm].tif   W x W node window, float32 GeoTIFF, uncompressed. Even i: metric coordinates with
                                                       10 m spacing and UTM-sized values; odd i: the tile's own degrees. _roundm (every
                                                       fourth window) asks the reader of the file to round the heights to whole metres
  thingi_<id>.<ext>                                    a Thingi10K mesh with 100 to T triangles, drawn uniformly

Sources: USGS 3DEP 1/3 arc-second (public domain, 17 U.S.C. 105); Thingi10K (each model under its own licence). Needs Pillow for the
elevation tiles only.
"""
import argparse
import csv
import io
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

USGS_BASE = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current"
# 20 1x1 degree tiles: mountains, canyons, coasts, plains, valleys and cliffs
USGS_TILES = [
    ("n39w106", "CO_Rockies"), ("n37w113", "UT_Zion"), ("n38w120", "CA_Sierra"), ("n36w113", "AZ_GrandCanyon"),
    ("n47w122", "WA_Cascades"), ("n36w084", "TN_Smokies"), ("n44w072", "NH_WhiteMtns"), ("n37w117", "CA_DeathValley"),
    ("n45w111", "MT_Yellowstone"), ("n35w107", "NM_Mesas"), ("n41w106", "WY_MedicineBow"), ("n39w079", "WV_Appalachians"),
    ("n36w093", "AR_Ozarks"), ("n30w090", "LA_DeltaPlain"), ("n29w082", "FL_FlatCoast"), ("n31w099", "TX_HillCountry"),
    ("n44w074", "NY_Adirondacks"), ("n48w124", "WA_Olympic"), ("n40w112", "UT_Wasatch"), ("n35w119", "CA_Tehachapi"),
]
NODATA = -999999.0
MIN_TRIS = 100


def thingi_pairs():
    """the shared Thingi10K fetch code (retries, listing)"""
    path = os.path.join(ROOT, "benchmarks", "BooleanComparison", "data")
    if path not in sys.path:
        sys.path.insert(0, path)
    import thingi_pairs as tp
    return tp


def inside(path, root):
    path, root = os.path.realpath(path), os.path.realpath(root)
    return os.path.commonpath([path, root]) == root


# --- elevation windows

def cog_header(hdr):
    """tile layout and georeferencing of a little-endian classic TIFF, from its first bytes"""
    if hdr[:2] != b"II" or struct.unpack("<H", hdr[2:4])[0] != 42:
        raise ValueError("not a little-endian classic TIFF")
    off = struct.unpack("<I", hdr[4:8])[0]
    tags = {}
    for i in range(struct.unpack("<H", hdr[off:off + 2])[0]):
        tag, typ, cnt, val = struct.unpack("<HHII", hdr[off + 2 + 12 * i:off + 14 + 12 * i])
        tags[tag] = (cnt, val)

    def array(tag, fmt, size):
        cnt, at = tags[tag]
        return struct.unpack("<%d%s" % (cnt, fmt), hdr[at:at + size * cnt])

    width, height, tw, th = tags[256][1], tags[257][1], tags[322][1], tags[323][1]
    return {
        "tw": tw, "th": th, "comp": tags[259][1], "pred": tags[317][1] if 317 in tags else 1,
        "offsets": array(324, "I", 4), "counts": array(325, "I", 4), "scale": array(33550, "d", 8), "tie": array(33922, "d", 8),
        "tiles_x": (width + tw - 1) // tw, "tiles_y": (height + th - 1) // th,
    }


def decode_tile(raw, tw, th, comp, pred):
    """one compressed float32 tile, wrapped as a one-strip TIFF so that libtiff (Pillow) decodes it"""
    from PIL import Image
    entries = [(256, 4, tw), (257, 4, th), (258, 3, 32), (259, 3, comp), (262, 3, 1), (273, 4, 0), (277, 3, 1), (278, 4, th),
               (279, 4, len(raw)), (317, 3, pred), (339, 3, 3)]
    data_off = 8 + 2 + 12 * len(entries) + 4
    buf = bytearray(b"II*\x00" + struct.pack("<IH", 8, len(entries)))
    for tag, typ, val in entries:
        buf += struct.pack("<HHII", tag, typ, 1, data_off if tag == 273 else val)
    buf += struct.pack("<I", 0) + raw
    img = Image.open(io.BytesIO(buf))
    return list(img.get_flattened_data() if hasattr(img, "get_flattened_data") else img.getdata())


def geotiff_bytes(pixels, nx, ny, x0, y_top, cell):
    """uncompressed float32 GeoTIFF with pixel scale, tie point and NODATA"""
    nodata = b"-999999\x00"
    payload = struct.pack("<%df" % (nx * ny), *pixels)
    n = 13
    scale_off = 8 + 2 + 12 * n + 4
    tie_off = scale_off + 24
    nodata_off = tie_off + 48
    entries = [(256, 4, 1, nx), (257, 4, 1, ny), (258, 3, 1, 32), (259, 3, 1, 1), (262, 3, 1, 1), (273, 4, 1, nodata_off + len(nodata)),
               (277, 3, 1, 1), (278, 4, 1, ny), (279, 4, 1, len(payload)), (339, 3, 1, 3), (33550, 12, 3, scale_off),
               (33922, 12, 6, tie_off), (42113, 2, len(nodata), nodata_off)]
    buf = bytearray(b"II*\x00" + struct.pack("<IH", 8, len(entries)))
    for e in entries:
        buf += struct.pack("<HHII", *e)
    buf += struct.pack("<I", 0) + struct.pack("<3d", cell, cell, 0.0) + struct.pack("<6d", 0.0, 0.0, 0.0, x0, y_top, 0.0)
    return bytes(buf + nodata + payload)


def window_candidates(seed):
    """(tile id, region, tile row, tile column) without end and without repeats, the tiles in turn; border tiles are left out"""
    rng = thingi_pairs().SplitMix64(seed)
    seen = set()
    order = list(range(len(USGS_TILES)))
    for i in range(len(order) - 1, 0, -1):
        j = rng.below(i + 1)
        order[i], order[j] = order[j], order[i]
    k = 0
    while True:
        tile, region = USGS_TILES[order[k % len(order)]]
        c = (tile, region, 1 + rng.below(19), 1 + rng.below(19))
        if c not in seen:
            seen.add(c)
            k += 1
            yield c


def crop_window(tile, tw, th, size):
    """the centre window of a tile; non-finite or absurd heights become NODATA. Returns (heights, number of valid nodes)"""
    r0, c0 = (th - size) // 2, (tw - size) // 2
    out, valid = [], 0
    for r in range(size):
        for v in tile[(r0 + r) * tw + c0:(r0 + r) * tw + c0 + size]:
            ok = math.isfinite(v) and -10000.0 <= v <= 10000.0
            out.append(float(v) if ok else NODATA)
            valid += ok
    return out, valid


def fetch_usgs(out, count, size, seed):
    tp = thingi_pairs()
    import urllib.request
    headers = {}

    def get(url, first, last):
        def read():
            req = urllib.request.Request(url, headers={"User-Agent": "real-sample/1.0", "Range": "bytes=%d-%d" % (first, last)})
            with urllib.request.urlopen(req, timeout=60) as r:
                return r.read()
        return tp.with_retries(read)

    done = tries = 0
    for tile, region, tr, tc in window_candidates(seed):
        if done == count:
            return
        tries += 1
        if tries > 3 * count + 20:
            raise RuntimeError("only %d of %d elevation windows have data" % (done, count))
        url = "%s/%s/USGS_13_%s.tif" % (USGS_BASE, tile, tile)
        if tile not in headers:
            headers[tile] = cog_header(get(url, 0, 16383))
        m = headers[tile]
        if tr >= m["tiles_y"] or tc >= m["tiles_x"]:
            continue
        at = tr * m["tiles_x"] + tc
        off, length = m["offsets"][at], m["counts"][at]
        if not off or not length:
            continue
        heights, valid = crop_window(decode_tile(get(url, off, off + length - 1), m["tw"], m["th"], m["comp"], m["pred"]), m["tw"], m["th"], size)
        if valid < size * size // 4:
            continue
        r0, c0 = tr * m["th"] + (m["th"] - size) // 2, tc * m["tw"] + (m["tw"] - size) // 2
        if done % 2 == 0:                       # UTM-sized metric coordinates, 10 m spacing
            lat = int(tile[1:3])
            cell, x0, y_top = 10.0, 450000.0 + c0 * 10.0, lat * 111000.0 - r0 * 10.0
        else:                                   # the tile's own degrees
            cell = m["scale"][0]
            x0, y_top = m["tie"][3] + c0 * cell, m["tie"][4] - r0 * cell
        name = "usgs_%03d_%s_%s_t%d_%d%s.tif" % (done, tile, region, tr, tc, "_roundm" if done % 4 == 2 else "")
        with open(os.path.join(out, name), "wb") as f:
            f.write(geotiff_bytes(heights, size, size, x0, y_top, cell))
        print(name, "valid nodes", valid, flush=True)
        done += 1


# --- Thingi10K

def thingi_sample(rows, available, count, seed, max_tris):
    """count ids drawn without repeats from the rows of geometry_data.csv with MIN_TRIS..max_tris triangles and a mesh file"""
    pool = sorted((r["file_id"] for r in rows if r["file_id"] in available and MIN_TRIS <= int(r["num_faces"]) <= max_tris), key=int)
    if count > len(pool):
        raise RuntimeError("%d models asked for, %d in the triangle range" % (count, len(pool)))
    rng = thingi_pairs().SplitMix64(seed)
    for i in range(count):
        j = i + rng.below(len(pool) - i)
        pool[i], pool[j] = pool[j], pool[i]
    return pool[:count]


def fetch_thingi(out, meta, count, seed, max_tris):
    tp = thingi_pairs()
    table = os.path.join(meta, "geometry_data.csv")
    tp.fetch_file(tp.BASE + "/resolve/main/metadata/geometry_data.csv", table)
    files = tp.file_list(meta)
    with open(table) as f:
        ids = thingi_sample(csv.DictReader(f), files, count, seed, max_tris)
    for k in ids:
        name = "thingi_%s%s" % (k, os.path.splitext(files[k])[1].lower())
        tp.fetch_file("%s/resolve/main/%s" % (tp.BASE, files[k]), os.path.join(out, name))
        print(name, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="new or empty folder outside the repository")
    ap.add_argument("--meta", help="folder for the Thingi10K metadata (default: <out>_meta)")
    ap.add_argument("--usgs", type=int, default=0)
    ap.add_argument("--thingi", type=int, default=0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--window", type=int, default=80, help="elevation window, nodes per side")
    ap.add_argument("--max-tris", type=int, default=100000)
    a = ap.parse_args(argv)
    out = os.path.abspath(a.out)
    meta = os.path.abspath(a.meta or out + "_meta")
    if inside(out, ROOT) or inside(meta, ROOT):
        ap.error("--out and --meta must be outside the repository")
    if not (0 <= a.usgs <= 100 and 0 <= a.thingi <= 100 and a.usgs + a.thingi >= 1):
        ap.error("--usgs and --thingi: 0 to 100, at least one case")
    if not 2 <= a.window <= 512:
        ap.error("--window: 2 to 512")
    os.makedirs(out, exist_ok=True)
    if os.listdir(out):
        ap.error("--out is not empty")
    if a.usgs:
        fetch_usgs(out, a.usgs, a.window, a.seed)
    if a.thingi:
        os.makedirs(meta, exist_ok=True)
        fetch_thingi(out, meta, a.thingi, a.seed, a.max_tris)
    print("sample: %d files, seed %d" % (len(os.listdir(out)), a.seed))
    return 0


if __name__ == "__main__":
    sys.exit(main())
