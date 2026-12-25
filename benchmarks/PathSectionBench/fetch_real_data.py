#!/usr/bin/env python3
"""Fetches public USGS 3DEP DEM windows and public CC0/CC-BY Objaverse .glb models
into a caller-provided temporary directory OUTSIDE the repository for PathSection
real-data verification (Issue #3923).

Never commits or keeps downloaded data; caller deletes --out after the run.

Sources & licences:
  - USGS 3DEP 1/3-arc-second Cloud-Optimized GeoTIFFs (AWS Open Data / prd-tnm):
    Public Domain (US Government work, 17 U.S.C. 105).
  - Objaverse 1.0 (.glb) selected from benchmarks/RealDataModulesThingi/objaverse_all_shards.csv
    (pinned HuggingFace revision 556637099bf4fa79ea7b239d0d9c328b8a2e9ac8):
    CC0 1.0 and CC BY 4.0 only.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
import os
import struct
import sys
import time
import urllib.request
from PIL import Image

USGS_BASE = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current"
OBJAVERSE_REV = "556637099bf4fa79ea7b239d0d9c328b8a2e9ac8"
OBJAVERSE_BASE = f"https://huggingface.co/datasets/allenai/objaverse/resolve/{OBJAVERSE_REV}/glbs"

# 20 diverse CONUS 1x1 degree USGS 3DEP 1/3-arc-second tiles spanning mountains, canyons,
# coasts, flat plains, valleys, and steep cliffs.
USGS_TILES = [
    ("n39w106", 39, -106, "CO_Rockies"),
    ("n37w113", 37, -113, "UT_Zion"),
    ("n38w120", 38, -120, "CA_Sierra"),
    ("n36w113", 36, -113, "AZ_GrandCanyon"),
    ("n47w122", 47, -122, "WA_Cascades"),
    ("n36w084", 36, -84, "TN_Smokies"),
    ("n44w072", 44, -72, "NH_WhiteMtns"),
    ("n37w117", 37, -117, "CA_DeathValley"),
    ("n45w111", 45, -111, "MT_Yellowstone"),
    ("n35w107", 35, -107, "NM_Mesas"),
    ("n41w106", 41, -106, "WY_MedicineBow"),
    ("n39w079", 39, -79, "WV_Appalachians"),
    ("n36w093", 36, -93, "AR_Ozarks"),
    ("n30w090", 30, -90, "LA_DeltaPlain"),
    ("n29w082", 29, -82, "FL_FlatCoast"),
    ("n31w099", 31, -99, "TX_HillCountry"),
    ("n44w074", 44, -74, "NY_Adirondacks"),
    ("n48w124", 48, -124, "WA_Olympic"),
    ("n40w112", 40, -112, "UT_Wasatch"),
    ("n35w119", 35, -119, "CA_Tehachapi"),
]


def _http_get(url: str, byte_range: str | None = None, timeout: int = 30) -> bytes:
    headers = {"User-Agent": "geometry3Sharp-PathSectionBench/1.0"}
    if byte_range is not None:
        headers["Range"] = f"bytes={byte_range}"
    last_err = None
    for attempt in range(4):
        try:
            req = urllib.request.Request(url, headers=headers)
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                return resp.read()
        except Exception as exc:
            last_err = exc
            time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"Failed fetching {url} ({byte_range}): {last_err}")


def _parse_cog_header(hdr: bytes) -> dict:
    if hdr[:2] != b"II" or struct.unpack("<H", hdr[2:4])[0] != 42:
        raise ValueError("Expected little-endian classic TIFF (version 42)")
    ifd_off = struct.unpack("<I", hdr[4:8])[0]
    n = struct.unpack("<H", hdr[ifd_off : ifd_off + 2])[0]
    tags = {}
    for i in range(n):
        pos = ifd_off + 2 + i * 12
        tag, typ, cnt, val = struct.unpack("<HHII", hdr[pos : pos + 12])
        tags[tag] = (typ, cnt, val)

    def read_u32_array(tag_id: int) -> list[int]:
        typ, cnt, off = tags[tag_id]
        return list(struct.unpack(f"<{cnt}I", hdr[off : off + 4 * cnt]))

    def read_f64_array(tag_id: int) -> list[float]:
        typ, cnt, off = tags[tag_id]
        return list(struct.unpack(f"<{cnt}d", hdr[off : off + 8 * cnt]))

    width = tags[256][2]
    height = tags[257][2]
    tw = tags[322][2]
    th = tags[323][2]
    comp = tags[259][2]
    pred = tags[317][2] if 317 in tags else 1
    offsets = read_u32_array(324)
    counts = read_u32_array(325)
    scale = read_f64_array(33550)
    tie = read_f64_array(33922)
    return {
        "width": width,
        "height": height,
        "tw": tw,
        "th": th,
        "comp": comp,
        "pred": pred,
        "offsets": offsets,
        "counts": counts,
        "scale": scale,
        "tie": tie,
        "tiles_x": (width + tw - 1) // tw,
        "tiles_y": (height + th - 1) // th,
    }


def _decode_cog_tile(raw: bytes, tw: int, th: int, comp: int, pred: int) -> list[float]:
    # Wrap the single raw COG tile as a 1-strip classic TIFF so libtiff (Pillow) decodes LZW + Predictor 3 natively.
    entries = [
        (256, 4, 1, tw),
        (257, 4, 1, th),
        (258, 3, 1, 32),
        (259, 3, 1, comp),
        (262, 3, 1, 1),
        (273, 4, 1, 0),
        (277, 3, 1, 1),
        (278, 4, 1, th),
        (279, 4, 1, len(raw)),
        (317, 3, 1, pred),
        (339, 3, 1, 3),
    ]
    data_off = 8 + 2 + len(entries) * 12 + 4
    buf = bytearray(b"II*\x00" + struct.pack("<IH", 8, len(entries)))
    for tag, typ, cnt_e, val in entries:
        if tag == 273:
            val = data_off
        buf += struct.pack("<HHII", tag, typ, cnt_e, val)
    buf += struct.pack("<I", 0) + raw
    img = Image.open(io.BytesIO(buf))
    return list(img.get_flattened_data() if hasattr(img, "get_flattened_data") else img.getdata())


def _write_uncompressed_geotiff(
    out_path: str,
    pixels: list[float],
    nx: int,
    ny: int,
    x0: float,
    y_top: float,
    cell_size: float,
) -> None:
    """Write a clean uncompressed float32 Predictor=1 GeoTIFF readable by geometry3Sharp GeoTiffReader."""
    nodata_str = b"-999999\x00"
    payload = struct.pack(f"<{nx * ny}f", *pixels)

    # Tags sorted strictly in ascending tag ID order (TIFF 6.0 spec).
    # External payloads: ModelPixelScale (24B), ModelTiepoint (48B), GDAL_NODATA (8B), ImageData.
    n_tags = 13
    ifd_end = 8 + 2 + n_tags * 12 + 4
    scale_off = ifd_end
    tie_off = scale_off + 24
    nodata_off = tie_off + 48
    img_off = nodata_off + len(nodata_str)

    entries = [
        (256, 4, 1, nx),                 # ImageWidth
        (257, 4, 1, ny),                 # ImageLength
        (258, 3, 1, 32),                 # BitsPerSample
        (259, 3, 1, 1),                  # Compression = None
        (262, 3, 1, 1),                  # Photometric = MinIsBlack
        (273, 4, 1, img_off),            # StripOffsets
        (277, 3, 1, 1),                  # SamplesPerPixel
        (278, 4, 1, ny),                 # RowsPerStrip
        (279, 4, 1, len(payload)),       # StripByteCounts
        (339, 3, 1, 3),                  # SampleFormat = IEEE float
        (33550, 12, 3, scale_off),       # ModelPixelScaleTag
        (33922, 12, 6, tie_off),         # ModelTiepointTag
        (42113, 2, len(nodata_str), nodata_off),  # GDAL_NODATA
    ]
    buf = bytearray(b"II*\x00" + struct.pack("<IH", 8, len(entries)))
    for tag, typ, cnt, val in entries:
        buf += struct.pack("<HHII", tag, typ, cnt, val)
    buf += struct.pack("<I", 0)
    buf += struct.pack("<3d", cell_size, cell_size, 0.0)
    buf += struct.pack("<6d", 0.0, 0.0, 0.0, x0, y_top, 0.0)
    buf += nodata_str
    buf += payload
    with open(out_path, "wb") as f:
        f.write(buf)


def fetch_usgs_windows(out_dir: str, count: int, win_size: int) -> list[dict]:
    records = []
    # Pick tile indices distributed across the interior of each 22x22 tile grid to avoid empty border tiles.
    tile_coords = [(4, 4), (4, 16), (10, 10), (16, 5), (16, 15)]
    win_idx = 0
    for tile_id, lat, lon, region in USGS_TILES:
        if win_idx >= count:
            break
        url = f"{USGS_BASE}/{tile_id}/USGS_13_{tile_id}.tif"
        try:
            hdr = _http_get(url, "0-16383")
            meta = _parse_cog_header(hdr)
        except Exception as exc:
            print(f"[SKIP TILE] {tile_id}: {exc}", file=sys.stderr)
            continue

        for tr, tc in tile_coords:
            if win_idx >= count:
                break
            if tr >= meta["tiles_y"] or tc >= meta["tiles_x"]:
                continue
            t_index = tr * meta["tiles_x"] + tc
            off = meta["offsets"][t_index]
            cnt = meta["counts"][t_index]
            if off == 0 or cnt == 0:
                continue
            try:
                raw = _http_get(url, f"{off}-{off + cnt - 1}")
                tile_px = _decode_cog_tile(raw, meta["tw"], meta["th"], meta["comp"], meta["pred"])
            except Exception as exc:
                print(f"[SKIP WIN] {tile_id} ({tr},{tc}): {exc}", file=sys.stderr)
                continue

            # Crop a win_size x win_size window from the center of the 512x512 tile.
            r0 = (meta["th"] - win_size) // 2
            c0 = (meta["tw"] - win_size) // 2
            crop = []
            valid = 0
            for r in range(win_size):
                row_start = (r0 + r) * meta["tw"] + c0
                for c in range(win_size):
                    v = tile_px[row_start + c]
                    if not math.isfinite(v) or v < -10000.0 or v > 10000.0:
                        crop.append(-999999.0)
                    else:
                        crop.append(float(v))
                        valid += 1
            if valid < (win_size * win_size) // 4:
                continue

            # Alternate UTM-like metric coordinates (10 m spacing) and raw USGS geographic coordinates,
            # and tag 25% with _roundm so PathSectionBench tests whole-metre exact on-path elevations.
            round_tag = "_roundm" if (win_idx % 4 == 2) else ""
            use_utm = (win_idx % 2 == 0)
            if use_utm:
                # Approximate metric easting/northing in UTM-magnitude range rounded to millimetres.
                x0 = round(450000.0 + (tc * 512 + c0) * 10.0, 3)
                y_top = round(lat * 111000.0 - (tr * 512 + r0) * 10.0, 3)
                cs = 10.0
            else:
                cs = meta["scale"][0]
                x0 = meta["tie"][3] + (tc * meta["tw"] + c0) * cs
                y_top = meta["tie"][4] - (tr * meta["th"] + r0) * cs

            fname = f"usgs_{win_idx:03d}_{tile_id}_{region}_t{tr}_{tc}{round_tag}.tif"
            fpath = os.path.join(out_dir, fname)
            _write_uncompressed_geotiff(fpath, crop, win_size, win_size, x0, y_top, cs)
            records.append({
                "type": "usgs_3dep",
                "file": fname,
                "tile": tile_id,
                "region": region,
                "crs_mode": "utm_10m" if use_utm else "raw_deg",
                "round_metres": bool(round_tag),
                "valid_nodes": valid,
                "license": "Public Domain (USGS 3DEP, 17 U.S.C. 105)",
            })
            win_idx += 1
            if win_idx % 10 == 0 or win_idx == count:
                print(f"  fetched {win_idx}/{count} USGS 3DEP windows...", flush=True)
    return records


def fetch_objaverse_models(out_dir: str, csv_path: str, count: int, max_faces: int = 25000) -> list[dict]:
    records = []
    with open(csv_path, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    chosen = []
    for r in rows:
        faces = int(r["faces"])
        if 300 <= faces <= max_faces and r["license"] in ("cc0", "by"):
            chosen.append(r)
        if len(chosen) >= count * 2:
            break

    fetched = 0
    for r in chosen:
        if fetched >= count:
            break
        uid, shard, lic, faces = r["uid"], r["shard"], r["license"], int(r["faces"])
        url = f"{OBJAVERSE_BASE}/{shard}/{uid}.glb"
        fname = f"web_{fetched:02d}_{uid[:12]}_{lic}_{faces}f.glb"
        fpath = os.path.join(out_dir, fname)
        try:
            data = _http_get(url, timeout=45)
            if len(data) > 25 * 1024 * 1024:
                continue
            with open(fpath, "wb") as out_f:
                out_f.write(data)
            records.append({
                "type": "objaverse_glb",
                "file": fname,
                "uid": uid,
                "shard": shard,
                "faces": faces,
                "license": "CC0 1.0" if lic == "cc0" else "CC BY 4.0",
                "bytes": len(data),
            })
            fetched += 1
            print(f"  fetched {fetched}/{count} web .glb models ({fname}, {len(data)//1024} KB)...", flush=True)
        except Exception as exc:
            print(f"[SKIP GLB] {uid}: {exc}", file=sys.stderr)
    return records


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="Temporary output directory OUTSIDE the git repository.")
    ap.add_argument("--usgs-count", type=int, default=3)
    ap.add_argument("--web-count", type=int, default=1)
    ap.add_argument("--win-size", type=int, default=80, help="USGS window width/height in grid nodes (80 -> 12,482 tris).")
    ap.add_argument("--objaverse-csv", default=os.path.join("benchmarks", "RealDataModulesThingi", "objaverse_all_shards.csv"))
    args = ap.parse_args()

    out_abs = os.path.abspath(args.out)
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    if out_abs.startswith(repo_root + os.sep) or out_abs == repo_root:
        sys.exit("Refusing to write real-data downloads inside the git repository!")

    os.makedirs(out_abs, exist_ok=True)
    manifest = []
    if args.usgs_count > 0:
        manifest.extend(fetch_usgs_windows(out_abs, args.usgs_count, args.win_size))
    if args.web_count > 0:
        manifest.extend(fetch_objaverse_models(out_abs, args.objaverse_csv, args.web_count))

    with open(os.path.join(out_abs, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"Fetched {len(manifest)} total real-data files into temporary folder.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
