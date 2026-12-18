#!/usr/bin/env python3
"""
Writes terrain epochs of the NRW open data (Geobasis NRW, licence dl-de/zero-2-0) as 1 m rasters for the lignite epoch dig test
(tests/geometry3Sharp.Tests/LigniteStress/LigniteEpochDigTests.cs, issue 3000 part 1). Nothing is committed: run on a runner or locally, point G3_EPOCH_DIR at --out.

  python3 epoch_rasters.py --out DIR --east0 321 --north0 5639 --km 6 [--products bdom2025,dom2022,dom2023]

Per 1 km tile one raw little-endian float32 file "{product}_{E}_{N}.f32" (1000 x 1000, north row first, NaN = no data), the layout of DgmTileStore.
  bdom2025: bDOM50 (image matching, points on a 0.5 m grid, flight 2025-03/04), mean per 1 m cell
  dom2022 : DOM1 (laser, 2022-01..03)
  dom2023 : nDOM50 (image matching 2023, 0.5 m, relative to the 2022 DGM1) + DGM1 2022, mean per 1 m cell
Needs: numpy, laspy[lazrs], tifffile, imagecodecs. Host: www.opengeodata.nrw.de only.
"""
import argparse, os, sys, urllib.request
import numpy as np

BASE = "https://www.opengeodata.nrw.de/produkte/geobasis/hm"


def fetch(url, path):
    if os.path.exists(path):
        return path
    tmp = path + ".part"
    with urllib.request.urlopen(url, timeout=300) as r, open(tmp, "wb") as f:
        while True:
            b = r.read(1 << 20)
            if not b:
                break
            f.write(b)
    os.replace(tmp, path)
    return path


def read_tif(path):
    import tifffile
    return tifffile.imread(path).astype(np.float64)


def bin_points(x, y, z, e, n):
    ix = np.clip((x - e * 1000.0).astype(np.int64), 0, 999)
    iy = np.clip((y - n * 1000.0).astype(np.int64), 0, 999)
    s = np.zeros((1000, 1000)); c = np.zeros((1000, 1000))
    np.add.at(s, (iy, ix), z); np.add.at(c, (iy, ix), 1.0)
    with np.errstate(invalid="ignore", divide="ignore"):
        m = np.where(c > 0, s / np.maximum(c, 1.0), np.nan)
    return m[::-1]   # north row first


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--east0", type=int, required=True)
    ap.add_argument("--north0", type=int, required=True)
    ap.add_argument("--km", type=int, default=6)
    ap.add_argument("--products", default="bdom2025,dom2022,dom2023")
    ap.add_argument("--cache", default=None, help="download cache (default: OUT/_cache)")
    a = ap.parse_args()
    prods = a.products.split(",")
    cache = a.cache or os.path.join(a.out, "_cache")
    os.makedirs(cache, exist_ok=True)
    for e in range(a.east0, a.east0 + a.km):
        for n in range(a.north0, a.north0 + a.km):
            for p in prods:
                dst = os.path.join(a.out, f"{p}_{e}_{n}.f32")
                if os.path.exists(dst):
                    continue
                try:
                    if p == "bdom2025":
                        import laspy
                        f = fetch(f"{BASE}/bdom50_las/bdom50_las/bdom50_32{e}_{n}_1_nw_2025.laz", os.path.join(cache, f"bdom_{e}_{n}.laz"))
                        las = laspy.read(f)
                        r = bin_points(np.asarray(las.x), np.asarray(las.y), np.asarray(las.z), e, n)
                    elif p == "dom2022":
                        f = fetch(f"{BASE}/dom1_tiff/dom1_tiff/dom1_32_{e}_{n}_1_nw_2022.tif", os.path.join(cache, f"dom1_{e}_{n}.tif"))
                        r = read_tif(f)
                    elif p == "dom2023":
                        f1 = fetch(f"{BASE}/ndom50_tiff/ndom50_tiff/ndom50_32{e}_{n}_1_nw_2023.tif", os.path.join(cache, f"ndom_{e}_{n}.tif"))
                        f2 = fetch(f"{BASE}/dgm1_tiff/dgm1_tiff/dgm1_32_{e}_{n}_1_nw_2022.tif", os.path.join(cache, f"dgm1_{e}_{n}.tif"))
                        nd = read_tif(f1).reshape(1000, 2, 1000, 2).mean(axis=(1, 3))
                        r = read_tif(f2) + nd
                    else:
                        raise ValueError("unknown product " + p)
                    r = np.where(np.abs(r) > 9000, np.nan, r)
                    r.astype("<f4").tofile(dst)
                    print("wrote", dst, "valid %.3f" % np.isfinite(r).mean(), flush=True)
                except Exception as ex:   # a missing tile is reported and left out (the loader treats it as no data)
                    print("FAILED", p, e, n, type(ex).__name__, ex, file=sys.stderr, flush=True)


if __name__ == "__main__":
    main()
