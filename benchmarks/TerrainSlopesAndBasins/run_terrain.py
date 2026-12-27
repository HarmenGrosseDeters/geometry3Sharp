#!/usr/bin/env python3
"""Independent real-data benchmark harness for gs.TerrainBasins and gs.TerrainSlopeDesign
(Group C of #3423, G2).

Uses Geobasis NRW DGM1 1 m GeoTIFF tiles (Datenlizenz Deutschland - Zero - Version 2.0,
dl-de/zero-2-0) drawn uniformly at random across the full 35,860-tile catalog.
No tile files are committed, and no place, site, or company names are used.
All judging runs in the independent C++17 Boost-1.0 judge (judge_terrain) and this
pure-stdlib + Pillow-reader harness with zero geometry3Sharp logic and zero GPL code.
"""

import argparse
import hashlib
import json
import math
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor

BENCH_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(BENCH_DIR, "..", ".."))
DRIVER_CS = os.path.join(BENCH_DIR, "Program.cs")
JUDGE_CPP = os.path.join(BENCH_DIR, "judge_terrain.cpp")
DRIVER_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "TerrainSlopesAndBasins.dll")
LIBRARY_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "geometry3Sharp.dll")
JUDGE_BIN = os.path.join(BENCH_DIR, "bin", "Release", "judge_terrain")

SEED_TERRAIN = 2026122403
NRW_DGM1_BASE = "https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff"
EXPECTED_CATALOG_COUNT = 35860
EXPECTED_CATALOG_NAMES_SHA256 = "9ff35dc6dccdd20a78751b0b44fe29f848a8c47980288f7d96d4abf7c97db5ed"
MANIFEST_PATH = os.path.join(BENCH_DIR, "results", "sample_manifest.json")
PATCH_CELLS = 80  # 81x81 vertices = 80x80 m = 12,800 triangles per tile
SLOPE_SCENARIOS = ["cut_pad", "fill_pad", "auto_open"]
ALL_MODES = ["basins"] + SLOPE_SCENARIOS

BASIN_VOL_REL_TOL = 1e-9
BASIN_VOL_ABS_TOL = 1e-12
BASIN_SPILL_TOL = 0.0  # exact vertex height equality on piecewise-linear TIN
SLOPE_VOL_REL_TOL = 1e-3
SLOPE_VOL_ABS_TOL = 1e-3
SLOPE_AREA2D_REL_TOL = 1e-5
SLOPE_REGION_COMP_Z_TOL = 1e-6
SLOPE_CATCH_BORDER_TOL = 1e-5
SLOPE_ORACLE_L1_REL_TOL = 0.01
SLOPE_ORACLE_L1_ABS_TOL = 0.005
SLOPE_WRONG_SIDE_ABS_TOL = 0.05
SLOPE_WRONG_SIDE_REL_TOL = 0.005
DEFAULT_DRIVER_TIMEOUT_S = 60.0
DEFAULT_JUDGE_TIMEOUT_S = 120.0

REQUIRED_BASINS_JUDGE_KEYS = (
    "all_finite",
    "ref_leaf_count",
    "n_flats_gt1",
    "max_flat_size",
    "ref_closed_node_count",
    "ref_closed_leaf_count",
    "ref_total_closed_leaf_capacity",
    "ref_closed_nodes",
)

REQUIRED_SLOPE_JUDGE_KEYS = (
    "reg_n_tris",
    "comp_n_tris",
    "reg_all_finite",
    "reg_valid_indices",
    "reg_dup_vert_tris",
    "comp_all_finite",
    "comp_valid_indices",
    "comp_dup_vert_tris",
    "inverted_slope_tris",
    "steep_slope_tris",
    "max_slope_ratio_vs_spec",
    "reg_comp_missing",
    "max_reg_comp_z_err",
    "reg_border_edges",
    "reg_border_non_toe_edges",
    "catch_missing_reg_border",
    "max_catch_to_reg_border_err",
    "reg_border_missing_catch",
    "max_reg_border_to_catch_err",
    "active_toe_samples",
    "toe_missing_on_region",
    "max_toe_region_err",
    "n_catch_pts",
    "catch_nonfinite",
    "catch_off_footprint",
    "max_catch_terrain_err",
    "inverted_comp_tris",
    "xy_overlap_pairs",
    "terr_area2d",
    "comp_area2d",
    "area2d_rel_err",
    "overlay_area_rel_err",
    "bbox_err",
    "ref_cut_vol",
    "ref_fill_vol",
    "ref_cut_area",
    "ref_fill_area",
    "oracle_reaches_boundary",
    "oracle_active_cells",
    "oracle_cut_vol",
    "oracle_fill_vol",
    "oracle_max_z_err",
    "oracle_p99_z_err",
    "oracle_mean_z_err",
    "oracle_l1_vol_diff",
    "oracle_wrong_side_vol", "oracle_undecided_vol",
)


class _CaseTimeout(BaseException):
    """Wall-clock timeout exception; inherits BaseException so Exception handlers cannot mask it."""


def _sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(1 << 16)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _git_head(cwd):
    try:
        out = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=cwd, stderr=subprocess.DEVNULL)
        return out.decode("utf-8").strip()
    except Exception:
        return "unknown"


def _compute_provenance():
    return {
        "library_commit": _git_head(REPO_ROOT),
        "harness_sha256": _sha256_file(os.path.abspath(__file__)),
        "driver_sha256": _sha256_file(DRIVER_CS),
        "judge_cpp_sha256": _sha256_file(JUDGE_CPP),
        "library_dll_sha256": _sha256_file(LIBRARY_DLL) if os.path.exists(LIBRARY_DLL) else "missing",
    }


def _splitmix64_next(state):
    state = (state + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
    return state, (z ^ (z >> 31)) & 0xFFFFFFFFFFFFFFFF


def deterministic_shuffle(items, seed):
    arr = list(items)
    state = seed & 0xFFFFFFFFFFFFFFFF
    for i in range(len(arr) - 1, 0, -1):
        state, r = _splitmix64_next(state)
        j = r % (i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


def _is_finite_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _is_nonneg_int(v):
    return isinstance(v, int) and not isinstance(v, bool) and v >= 0


def write_g3tb(path, verts, tris, groups=None):
    has_g = 1 if groups is not None else 0
    with open(path, "wb") as f:
        f.write(b"G3TB")
        f.write(struct.pack("<iiii", 1, len(verts), len(tris), has_g))
        buf = bytearray()
        for x, y, z in verts:
            buf.extend(struct.pack("<ddd", float(x), float(y), float(z)))
        for a, b, c in tris:
            buf.extend(struct.pack("<iii", int(a), int(b), int(c)))
        if has_g:
            for g in groups:
                buf.extend(struct.pack("<i", int(g)))
        f.write(buf)


def read_g3tb(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 20 or data[:4] != b"G3TB":
        raise ValueError("invalid G3TB")
    ver, nv, nt, has_g = struct.unpack("<iiii", data[4:20])
    if ver != 1 or nv < 0 or nt < 0 or has_g not in (0, 1):
        raise ValueError("invalid G3TB header")
    off = 20
    verts = list(struct.iter_unpack("<ddd", data[off : off + nv * 24]))
    off += nv * 24
    tris = list(struct.iter_unpack("<iii", data[off : off + nt * 12]))
    off += nt * 12
    groups = None
    if has_g:
        groups = [x[0] for x in struct.iter_unpack("<i", data[off : off + nt * 4])]
    return verts, tris, groups


def write_catch_bin(path, lines):
    with open(path, "wb") as f:
        f.write(struct.pack("<i", len(lines)))
        for closed, pts in lines:
            f.write(struct.pack("<ii", len(pts), 1 if closed else 0))
            for x, y, z in pts:
                f.write(struct.pack("<ddd", float(x), float(y), float(z)))


def read_catch_bin(path):
    with open(path, "rb") as f:
        data = f.read()
    (n_lines,) = struct.unpack("<i", data[:4])
    off = 4
    lines = []
    for _ in range(n_lines):
        np, cl = struct.unpack("<ii", data[off : off + 8])
        off += 8
        pts = list(struct.iter_unpack("<ddd", data[off : off + np * 24]))
        off += np * 24
        lines.append((cl != 0, pts))
    return lines


def build_grid_tin(z_rows, x0, y0, step=1.0):
    """Build a strictly CCW-in-XY TIN from a (ny x nx) row-major grid z_rows[row][col],
    where row 0 is at y = y0 (south) and row increases north."""
    ny = len(z_rows)
    nx = len(z_rows[0])
    verts = []
    for j in range(ny):
        yj = y0 + j * step
        row = z_rows[j]
        for i in range(nx):
            verts.append((x0 + i * step, yj, float(row[i])))
    tris = []
    for j in range(ny - 1):
        r0 = j * nx
        r1 = (j + 1) * nx
        for i in range(nx - 1):
            v00 = r0 + i
            v10 = v00 + 1
            v01 = r1 + i
            v11 = v01 + 1
            tris.append((v00, v10, v11))
            tris.append((v00, v11, v01))
    return verts, tris


def load_geotiff_patch(tif_path, patch_cells=PATCH_CELLS, quantize_step=0.0):
    """Read an NRW DGM1 float32 GeoTIFF tile and deterministically extract a nodata-free
    (patch_cells+1) x (patch_cells+1) window in UTM coordinates (row 0 = south, increasing north)."""
    from PIL import Image

    with Image.open(tif_path) as im:
        if im.mode != "F":
            return None, f"unexpected_geotiff_mode:{im.mode}"
        w, h = im.size
        scale = im.tag_v2.get(33550)
        tie = im.tag_v2.get(33922)
        if not scale or not tie or len(scale) < 2 or len(tie) < 5:
            return None, "missing_geotiff_tags"
        sx, sy = float(scale[0]), float(scale[1])
        if not (math.isfinite(sx) and math.isfinite(sy) and sx > 0.0 and sy > 0.0 and abs(sx - sy) <= 1e-9):
            return None, f"invalid_geotiff_scale:{sx},{sy}"
        if any(not math.isfinite(float(tie[k])) for k in range(5)) or tuple(float(tie[k]) for k in range(3)) != (0.0, 0.0, 0.0):
            return None, "unsupported_geotiff_tiepoint"
        # Tiepoint (0,0,0) -> (origin_x, origin_y_north, 0); GeoTIFF rows run north -> south
        ox = float(tie[3])
        oy_north = float(tie[4])
        raw = im.tobytes()
    if len(raw) != w * h * 4:
        return None, f"unexpected_geotiff_bytes:{len(raw)}"
    vals = struct.unpack(f"<{w * h}f", raw)

    n = patch_cells + 1
    if w < n or h < n:
        return None, "tile_smaller_than_patch"

    # Candidate top-left window starts: center first, then deterministic grid scan
    cands = [((h - n) // 2, (w - n) // 2)]
    for r0 in range(0, h - n + 1, 80):
        for c0 in range(0, w - n + 1, 80):
            if (r0, c0) != cands[0]:
                cands.append((r0, c0))

    for r0, c0 in cands:
        ok = True
        rows_ns = []
        for r in range(r0, r0 + n):
            base = r * w + c0
            sl = vals[base : base + n]
            for v in sl:
                if not math.isfinite(v) or v < -500.0 or v > 5000.0:
                    ok = False
                    break
            if not ok:
                break
            rows_ns.append(sl)
        if ok:
            # Flip north->south rows to south->north so y increases with row index
            rows_sn = list(reversed(rows_ns))
            if quantize_step > 0.0:
                rows_sn = [
                    [round(v / quantize_step) * quantize_step for v in row]
                    for row in rows_sn
                ]
            # Pixel center coordinates in UTM: x = ox + (c + 0.5)*sx, y = oy_north - (r + 0.5)*sy
            x_south_west = ox + (c0 + 0.5) * sx
            y_south_west = oy_north - (r0 + n - 1 + 0.5) * sy
            return {
                "z_rows": rows_sn,
                "x0": x_south_west,
                "y0": y_south_west,
                "step": sx,
                "win_r0": r0,
                "win_c0": c0,
            }, "ok"
    return None, "no_nodata_free_window"


def make_synthetic_stress_patch(kind):
    """5 procedural flat / equal-height stress patches (81x81 vertices = 80x80 m)."""
    n = PATCH_CELLS + 1
    x0, y0 = 350000.0, 5680000.0
    if kind == "syn_flat_sheet":
        # Perfectly flat plateau z = 100.0 m everywhere
        z_rows = [[100.0 for _ in range(n)] for _ in range(n)]
    elif kind == "syn_terraced_bowl":
        # Flat-bottomed bowl with flat terraces at z = 90, 94, 98, 100 m
        z_rows = []
        for j in range(n):
            row = []
            for i in range(n):
                r = max(abs(i - 40), abs(j - 40))
                if r <= 8:
                    z = 90.0
                elif r <= 18:
                    z = 94.0
                elif r <= 28:
                    z = 98.0
                else:
                    z = 100.0
                row.append(z)
            z_rows.append(row)
    elif kind == "syn_triple_equal_saddle":
        # 3 distinct flat-bottomed basins (z = 92, 93, 94) all merging at a single equal-height flat saddle z = 97 inside rim z = 100
        z_rows = [[100.0 for _ in range(n)] for _ in range(n)]
        for j in range(10, 71):
            for i in range(10, 71):
                z_rows[j][i] = 97.0  # shared equal-height saddle shelf
        for j in range(18, 30):
            for i in range(18, 30):
                z_rows[j][i] = 92.0
        for j in range(18, 30):
            for i in range(50, 62):
                z_rows[j][i] = 93.0
        for j in range(50, 62):
            for i in range(34, 46):
                z_rows[j][i] = 94.0
    elif kind == "syn_flat_rim_shelf":
        # Deep pit with a wide equal-height flat rim shelf at z = 96 draining to a single boundary outlet at z = 96
        z_rows = [[100.0 for _ in range(n)] for _ in range(n)]
        for j in range(15, 65):
            for i in range(15, 65):
                z_rows[j][i] = 96.0
        for j in range(28, 52):
            for i in range(28, 52):
                z_rows[j][i] = 91.0
        for i in range(65, n):
            z_rows[40][i] = 96.0  # flat channel connecting shelf to boundary
    elif kind == "syn_stepped_plateau":
        # Two-level stepped flat plateau (west z=100, east z=104) to stress Auto cut/fill crossing a flat step
        z_rows = []
        for j in range(n):
            row = [100.0 if i < 40 else (102.0 if i == 40 else 104.0) for i in range(n)]
            z_rows.append(row)
    else:
        raise ValueError(f"Unknown synthetic stress kind: {kind}")
    return {"z_rows": z_rows, "x0": x0, "y0": y0, "step": 1.0, "win_r0": 0, "win_c0": 0}


def build_slope_spec(patch, scenario, local_frame=True):
    z_rows = patch["z_rows"]
    x0, y0, step = patch["x0"], patch["y0"], patch["step"]
    ny = len(z_rows)
    nx = len(z_rows[0])
    cx = nx // 2
    cy = ny // 2

    if scenario in ("cut_pad", "fill_pad"):
        # Closed 20x20 m interior pad centered at (cx, cy) -> indices [cx-10 .. cx+10]
        half = 10
        sub_zs = [z_rows[j][i] for j in range(cy - half, cy + half + 1) for i in range(cx - half, cx + half + 1)]
        if scenario == "cut_pad":
            z_pad = min(sub_zs) - 3.0
            direction = "Cut"
            ratio = 1.5
        else:
            z_pad = max(sub_zs) + 3.0
            direction = "Fill"
            ratio = 2.0
        xa = x0 + (cx - half) * step
        xb = x0 + (cx + half) * step
        ya = y0 + (cy - half) * step
        yb = y0 + (cy + half) * step
        # CCW closed square; Side = Outside builds slope outward onto terrain
        pts = [[xa, ya, z_pad], [xb, ya, z_pad], [xb, yb, z_pad], [xa, yb, z_pad]]
        return {
            "direction": direction,
            "closed": True,
            "side": "Outside",
            "slope_ratio": ratio,
            "tolerance": 0.05,
            "local_frame": local_frame,
            "points": pts,
        }
    elif scenario == "auto_open":
        # Open 3-segment interior polyline (24 m span across patch center), Side = Left, Direction = Auto
        # Elevation = median terrain elevation along toe (or +1.5 m offset if completely flat so Auto has nonzero earthwork)
        ij_pts = [(cx - 12, cy - 2), (cx - 4, cy + 2), (cx + 4, cy - 2), (cx + 12, cy + 2)]
        zs = sorted(z_rows[j][i] for i, j in ij_pts)
        z_med = 0.5 * (zs[1] + zs[2])
        # If completely flat along toe, nudge by -1.5 m so the slope is non-trivial
        if zs[-1] - zs[0] < 1e-6:
            z_med -= 1.5
        pts = [[x0 + i * step, y0 + j * step, z_med] for i, j in ij_pts]
        return {
            "direction": "Auto",
            "closed": False,
            "side": "Left",
            "slope_ratio": 1.5,
            "tolerance": 0.05,
            "local_frame": local_frame,
            "points": pts,
        }
    else:
        raise ValueError(f"Unknown scenario: {scenario}")


def _load_sample_manifest(manifest_path=MANIFEST_PATH):
    if not os.path.exists(manifest_path):
        return None
    with open(manifest_path, "r", encoding="utf-8") as f:
        return json.load(f)


def _verify_tile_sha256(tif_path, expected_sha):
    if not expected_sha:
        return
    actual = _sha256_file(tif_path)
    if actual != expected_sha:
        raise RuntimeError(
            f"Tile SHA-256 mismatch for {os.path.basename(tif_path)}: "
            f"actual={actual} != expected={expected_sha}"
        )


def _catalog_names_sha256(sorted_names):
    return hashlib.sha256(("\n".join(sorted_names) + "\n").encode("utf-8")).hexdigest()


def plan_cases(data_dir, seed=SEED_TERRAIN, allow_live_catalog=False):
    os.makedirs(data_dir, exist_ok=True)
    idx_path = os.path.join(data_dir, "index.json")
    if not os.path.exists(idx_path):
        print(f"Downloading NRW DGM1 catalog index.json ...")
        if not _download_one(f"{NRW_DGM1_BASE}/index.json", idx_path):
            raise RuntimeError(f"Failed to download NRW DGM1 catalog from {NRW_DGM1_BASE}/index.json")
    with open(idx_path, "r", encoding="utf-8") as f:
        catalog = json.load(f)
    names = sorted(e["name"] for e in catalog["datasets"][0]["files"] if e["name"].endswith(".tif"))
    cat_sha = _catalog_names_sha256(names)
    if not allow_live_catalog:
        if len(names) != EXPECTED_CATALOG_COUNT:
            raise RuntimeError(
                f"NRW DGM1 catalog count mismatch: got {len(names)}, expected {EXPECTED_CATALOG_COUNT}. "
                "The live catalog changed; cannot reproduce the pinned sample."
            )
        if cat_sha != EXPECTED_CATALOG_NAMES_SHA256:
            raise RuntimeError(
                f"NRW DGM1 catalog sorted-names SHA-256 mismatch: got {cat_sha}, expected {EXPECTED_CATALOG_NAMES_SHA256}. "
                "Tile names changed; cannot reproduce the pinned sample."
            )

    manifest = _load_sample_manifest()
    tile_sha_map = manifest.get("tiles_sha256", {}) if isinstance(manifest, dict) else {}

    shuffled = deterministic_shuffle(names, seed)

    def _tile_case(idx_v, split, kind, tile_name, qstep, lf):
        c = {
            "idx": idx_v,
            "split": split,
            "kind": kind,
            "tile_name": tile_name,
            "quantize_step": qstep,
            "local_frame": lf,
        }
        if tile_name is not None and tile_name in tile_sha_map:
            c["tile_sha256"] = tile_sha_map[tile_name]
        return c

    cases = []
    idx = 0
    # Pilot: 10 unseen tiles
    for i in range(10):
        cases.append(_tile_case(idx, "pilot", "real_utm", shuffled[i], 0.0, True))
        idx += 1
    # Unseen main: 100 tiles
    for i in range(10, 110):
        cases.append(_tile_case(idx, "main", "real_utm", shuffled[i], 0.0, True))
        idx += 1
    # Stress: 10 quantized_flat + 5 raw_utm + 5 synthetic_flat = 20 cases
    for i in range(110, 120):
        cases.append(_tile_case(idx, "stress", "quantized_flat", shuffled[i], 0.25, True))
        idx += 1
    for i in range(120, 125):
        cases.append(_tile_case(idx, "stress", "raw_utm", shuffled[i], 0.0, False))
        idx += 1
    for syn_kind in (
        "syn_flat_sheet",
        "syn_terraced_bowl",
        "syn_triple_equal_saddle",
        "syn_flat_rim_shelf",
        "syn_stepped_plateau",
    ):
        cases.append(_tile_case(idx, "stress", syn_kind, None, 0.0, True))
        idx += 1

    out_path = os.path.join(data_dir, "cases_terrain.jsonl")
    with open(out_path, "w", encoding="utf-8") as f:
        for c in cases:
            f.write(json.dumps(c, separators=(",", ":")) + "\n")
    return out_path, len(names), len(cases)


BASIN_NODE_NUM_FIELDS = ("min_height", "level", "spill_level", "capacity", "area_spill", "vol_half", "area_half")


def _validate_basin_nodes(nodes, label):
    if not isinstance(nodes, list):
        return f"invalid_{label}_closed_nodes"
    for nd in nodes:
        if not isinstance(nd, dict):
            return f"invalid_{label}_node_type"
        if not isinstance(nd.get("is_leaf"), bool):
            return f"invalid_{label}_node_is_leaf"
        for fld in BASIN_NODE_NUM_FIELDS:
            if not _is_finite_number(nd.get(fld)):
                return f"non_finite_{label}_node_field:{fld}"
    return None


def _node_sort_key(nd):
    return (
        1 if nd["is_leaf"] else 0,
        round(float(nd["min_height"]), 12),
        round(float(nd["level"]), 12),
        round(float(nd["spill_level"]), 12),
        round(float(nd["capacity"]), 9),
        round(float(nd["area_spill"]), 9),
        round(float(nd["vol_half"]), 9),
        round(float(nd["area_half"]), 9),
    )


def classify_basins_verdict(
    driver_rec,
    judge_rec,
    *,
    timed_out=False,
    crashed=False,
    patch_failed=False,
    judge_failed=False,
):
    if timed_out:
        return "timeout", "driver_timeout", {}
    if crashed:
        return "crash", "driver_crash", {}
    if patch_failed:
        return "not_judged", "patch_load_failed", {}
    if judge_failed or not isinstance(driver_rec, dict) or not isinstance(judge_rec, dict):
        return "not_judged", "judge_failed_or_missing", {}
    if "ok" not in driver_rec or not isinstance(driver_rec["ok"], bool):
        return "not_judged", "missing_driver_ok", {}
    for k in REQUIRED_BASINS_JUDGE_KEYS:
        if k not in judge_rec:
            return "not_judged", f"missing_judge_key:{k}", {}
    if not isinstance(judge_rec["all_finite"], bool):
        return "not_judged", "invalid_bool_key:all_finite", {}
    for ik in ("ref_leaf_count", "n_flats_gt1", "max_flat_size", "ref_closed_node_count", "ref_closed_leaf_count"):
        if not _is_nonneg_int(judge_rec[ik]):
            return "not_judged", f"invalid_int_key:{ik}", {}
    if not _is_finite_number(judge_rec["ref_total_closed_leaf_capacity"]):
        return "not_judged", "non_finite_judge_key:ref_total_closed_leaf_capacity", {}
    ref_nodes_err = _validate_basin_nodes(judge_rec["ref_closed_nodes"], "ref")
    if ref_nodes_err is not None:
        return "not_judged", ref_nodes_err, {}

    if not driver_rec["ok"]:
        return "refused", f"status={driver_rec.get('status')}:{driver_rec.get('message', '')[:250]}", {}

    for dk in ("leaf_count", "closed_node_count", "closed_leaf_count"):
        if dk not in driver_rec or not _is_nonneg_int(driver_rec[dk]):
            return "not_judged", f"invalid_driver_int:{dk}", {}
    drv_nodes_err = _validate_basin_nodes(driver_rec.get("closed_nodes"), "driver")
    if drv_nodes_err is not None:
        return "not_judged", drv_nodes_err, {}

    if not judge_rec["all_finite"]:
        return "wrong_basins", "non_finite_input_accepted", {}

    if driver_rec["leaf_count"] != judge_rec["ref_leaf_count"]:
        return (
            "wrong_basins",
            f"leaf_count:{driver_rec['leaf_count']}!=ref:{judge_rec['ref_leaf_count']}",
            {},
        )
    drv_nodes = driver_rec["closed_nodes"]
    ref_nodes = judge_rec["ref_closed_nodes"]
    if len(drv_nodes) != len(ref_nodes) or driver_rec["closed_leaf_count"] != judge_rec["ref_closed_leaf_count"]:
        return (
            "wrong_basins",
            f"closed_nodes:{len(drv_nodes)}({driver_rec['closed_leaf_count']})!=ref:{len(ref_nodes)}({judge_rec['ref_closed_leaf_count']})",
            {},
        )

    drv_sorted = sorted(drv_nodes, key=_node_sort_key)
    ref_sorted = sorted(ref_nodes, key=_node_sort_key)

    max_spill_err = 0.0
    max_vol_rel_err = 0.0
    max_area_rel_err = 0.0
    for dn, rn in zip(drv_sorted, ref_sorted):
        if dn["is_leaf"] != rn["is_leaf"]:
            return "wrong_basins", "node_is_leaf_mismatch", {}
        h_err = max(
            abs(dn["min_height"] - rn["min_height"]),
            abs(dn["level"] - rn["level"]),
            abs(dn["spill_level"] - rn["spill_level"]),
        )
        if h_err > max_spill_err:
            max_spill_err = h_err
        for vf in ("capacity", "vol_half"):
            diff = abs(dn[vf] - rn[vf])
            rel = diff / max(abs(rn[vf]), 1e-12)
            if diff > BASIN_VOL_ABS_TOL and rel > max_vol_rel_err:
                max_vol_rel_err = rel
        for af in ("area_spill", "area_half"):
            diff = abs(dn[af] - rn[af])
            rel = diff / max(abs(rn[af]), 1e-12)
            if diff > BASIN_VOL_ABS_TOL and rel > max_area_rel_err:
                max_area_rel_err = rel

    diag = {
        "max_spill_err": max_spill_err,
        "max_vol_rel_err": max_vol_rel_err,
        "max_area_rel_err": max_area_rel_err,
    }
    if max_spill_err > BASIN_SPILL_TOL:
        return "wrong_basins", f"max_spill_err={max_spill_err:.3e}", diag
    if max_vol_rel_err > BASIN_VOL_REL_TOL:
        return "wrong_basins", f"max_vol_rel_err={max_vol_rel_err:.3e}", diag
    if max_area_rel_err > BASIN_VOL_REL_TOL:
        return "wrong_basins", f"max_area_rel_err={max_area_rel_err:.3e}", diag
    return "right", "ok", diag


def classify_slope_verdict(
    driver_rec,
    judge_rec,
    *,
    tolerance=0.05,
    timed_out=False,
    crashed=False,
    patch_failed=False,
    judge_failed=False,
    daylight_rec=None,
):
    if timed_out:
        return "timeout", "driver_timeout", {}
    if crashed:
        return "crash", "driver_crash", {}
    if patch_failed:
        return "not_judged", "patch_load_failed", {}
    if not isinstance(driver_rec, dict) or "ok" not in driver_rec or not isinstance(driver_rec["ok"], bool):
        return "not_judged", "missing_driver_ok", {}

    status = driver_rec.get("status", "")
    is_complete = driver_rec.get("is_complete")
    if not driver_rec["ok"] or status != "Success" or is_complete is not True:
        diag = {}
        msg = str(driver_rec.get("message", ""))[:250]
        if status == "NoDaylight":
            if isinstance(daylight_rec, dict) and isinstance(daylight_rec.get("oracle_reaches_boundary"), bool):
                genuine = daylight_rec["oracle_reaches_boundary"]
                diag["nodaylight_genuine"] = genuine
                diag["oracle_reaches_boundary"] = genuine
                if _is_finite_number(daylight_rec.get("oracle_cut_vol")):
                    diag["oracle_cut_vol"] = daylight_rec["oracle_cut_vol"]
                if _is_finite_number(daylight_rec.get("oracle_fill_vol")):
                    diag["oracle_fill_vol"] = daylight_rec["oracle_fill_vol"]
                return "refused", f"status={status}:complete={is_complete}:genuine={genuine}:{msg}", diag
            return "refused", f"status={status}:complete={is_complete}:genuine=unchecked:{msg}", diag
        return "refused", f"status={status}:complete={is_complete}:{msg}", diag

    if judge_failed or not isinstance(judge_rec, dict):
        return "not_judged", "judge_failed_or_missing", {}

    for k in REQUIRED_SLOPE_JUDGE_KEYS:
        if k not in judge_rec:
            return "not_judged", f"missing_judge_key:{k}", {}
    for bk in ("reg_all_finite", "reg_valid_indices", "comp_all_finite", "comp_valid_indices", "oracle_reaches_boundary"):
        if not isinstance(judge_rec[bk], bool):
            return "not_judged", f"invalid_bool_key:{bk}", {}
    for ik in (
        "reg_n_tris", "comp_n_tris", "reg_dup_vert_tris", "comp_dup_vert_tris",
        "inverted_slope_tris", "steep_slope_tris",
        "reg_comp_missing", "reg_border_edges", "reg_border_non_toe_edges",
        "catch_missing_reg_border", "reg_border_missing_catch",
        "active_toe_samples", "toe_missing_on_region",
        "n_catch_pts", "catch_nonfinite", "catch_off_footprint",
        "inverted_comp_tris", "xy_overlap_pairs", "oracle_active_cells",
    ):
        if not _is_nonneg_int(judge_rec[ik]):
            return "not_judged", f"invalid_int_key:{ik}", {}

    # 1. Basic finiteness, index validity, and non-empty composite
    if (
        not judge_rec["reg_all_finite"]
        or not judge_rec["reg_valid_indices"]
        or judge_rec["reg_dup_vert_tris"] > 0
        or not judge_rec["comp_all_finite"]
        or not judge_rec["comp_valid_indices"]
        or judge_rec["comp_dup_vert_tris"] > 0
    ):
        return "wrong_shape", "non_finite_or_invalid_mesh", {}
    if judge_rec["comp_n_tris"] == 0:
        return "wrong_shape", "empty_composite", {}

    for fk in (
        "max_slope_ratio_vs_spec", "max_reg_comp_z_err",
        "max_catch_to_reg_border_err", "max_reg_border_to_catch_err",
        "max_toe_region_err", "max_catch_terrain_err",
        "terr_area2d", "comp_area2d", "area2d_rel_err", "overlay_area_rel_err", "bbox_err",
        "ref_cut_vol", "ref_fill_vol", "ref_cut_area", "ref_fill_area",
        "oracle_cut_vol", "oracle_fill_vol", "oracle_max_z_err", "oracle_p99_z_err",
        "oracle_mean_z_err", "oracle_l1_vol_diff", "oracle_wrong_side_vol", "oracle_undecided_vol",
    ):
        if not _is_finite_number(judge_rec[fk]):
            return "not_judged", f"non_finite_judge_key:{fk}", {}

    for dfk in ("cut_volume", "fill_volume", "volume", "piece_vol_sum", "used_toe_lowering"):
        if not _is_finite_number(driver_rec.get(dfk)):
            return "not_judged", f"non_finite_driver_key:{dfk}", {}

    if judge_rec["inverted_comp_tris"] > 0:
        return "wrong_shape", f"inverted_comp_tris={judge_rec['inverted_comp_tris']}", {}
    if judge_rec["xy_overlap_pairs"] > 0:
        return "wrong_shape", f"xy_overlap_pairs={judge_rec['xy_overlap_pairs']}", {}
    if judge_rec["area2d_rel_err"] > SLOPE_AREA2D_REL_TOL:
        return "wrong_shape", f"area2d_rel_err={judge_rec['area2d_rel_err']:.3e}", {}
    if judge_rec["bbox_err"] > max(1e-4, 2.0 * tolerance):
        return "wrong_shape", f"bbox_err={judge_rec['bbox_err']:.4f}", {}

    # 2. Slope angle guarantee (never steeper than specified, upward-facing, registered 1 + 1e-6 limit)
    if judge_rec["inverted_slope_tris"] > 0:
        return "wrong_slope_angle", f"inverted_slope_tris={judge_rec['inverted_slope_tris']}", {}
    if judge_rec["steep_slope_tris"] > 0:
        return (
            "wrong_slope_angle",
            f"steep_slope_tris={judge_rec['steep_slope_tris']}(max_ratio={judge_rec['max_slope_ratio_vs_spec']:.7f})",
            {},
        )

    # 3. Non-empty SlopeRegion & CatchLines whenever earthwork is ordered or moved
    oracle_total = float(judge_rec["oracle_cut_vol"]) + float(judge_rec["oracle_fill_vol"])
    ref_total = float(judge_rec["ref_cut_vol"]) + float(judge_rec["ref_fill_vol"])
    earth_expected = (oracle_total > 1e-2) or (ref_total > 1e-2)
    if earth_expected and judge_rec["reg_n_tris"] == 0:
        return "wrong_shape", "empty_slope_region_with_earthwork", {}
    if earth_expected and judge_rec["n_catch_pts"] == 0:
        return "wrong_toe_or_catch", "empty_catch_lines_with_earthwork", {}

    # 4. Registered toe support on SlopeRegion & catch line on terrain
    if judge_rec["toe_missing_on_region"] > 0:
        return (
            "wrong_toe_or_catch",
            f"toe_missing_on_region={judge_rec['toe_missing_on_region']}/{judge_rec['active_toe_samples']}",
            {},
        )
    toe_tol = float(driver_rec["used_toe_lowering"]) + tolerance + 1e-3
    if judge_rec["max_toe_region_err"] > toe_tol:
        return (
            "wrong_toe_or_catch",
            f"max_toe_region_err={judge_rec['max_toe_region_err']:.5f}>{toe_tol:.5f}",
            {},
        )
    if judge_rec["catch_nonfinite"] > 0 or judge_rec["catch_off_footprint"] > 0:
        return (
            "wrong_toe_or_catch",
            f"catch_nonfinite={judge_rec['catch_nonfinite']},off_fp={judge_rec['catch_off_footprint']}",
            {},
        )
    catch_tol = max(1e-3, tolerance)
    if judge_rec["max_catch_terrain_err"] > catch_tol:
        return "wrong_toe_or_catch", f"max_catch_terrain_err={judge_rec['max_catch_terrain_err']:.5f}>{catch_tol}", {}
    if driver_rec["used_toe_lowering"] > tolerance + 1e-6:
        return "wrong_toe_or_catch", f"used_toe_lowering={driver_rec['used_toe_lowering']:.5f}>{tolerance}", {}

    # 5. Ordered-surface agreement (composite height, wrong-side earthwork, L1 volume difference vs ordered cone envelope)
    ws_tol = max(SLOPE_WRONG_SIDE_ABS_TOL, SLOPE_WRONG_SIDE_REL_TOL * max(1.0, oracle_total))
    if judge_rec["oracle_wrong_side_vol"] > ws_tol:
        return "wrong_shape", f"wrong_side_vol={judge_rec['oracle_wrong_side_vol']:.3f}>{ws_tol:.3f}", {}
    p99_tol = 0.5 * tolerance
    if judge_rec["oracle_p99_z_err"] > p99_tol:
        return "wrong_shape", f"oracle_p99_z_err={judge_rec['oracle_p99_z_err']:.4f}>{p99_tol:.4f}", {}
    max_z_tol = tolerance
    if judge_rec["oracle_max_z_err"] > max_z_tol:
        return "wrong_shape", f"oracle_max_z_err={judge_rec['oracle_max_z_err']:.4f}>{max_z_tol:.4f}", {}
    l1_tol = max(SLOPE_ORACLE_L1_ABS_TOL, SLOPE_ORACLE_L1_REL_TOL * oracle_total)
    if judge_rec["oracle_l1_vol_diff"] > l1_tol:
        return "wrong_shape", f"oracle_l1_vol_diff={judge_rec['oracle_l1_vol_diff']:.3f}>{l1_tol:.3f}", {}

    # 5b. SlopeRegion height agreement with Composite (every vertex and every triangle midpoint, limit 1e-6 m; where cut and fill meet at
    # the toe, SlopeRegion has both heights and Composite one, up to twice the toe lowering apart: docs/guides/terrain-and-pointclouds.md)
    reg_comp_tol = SLOPE_REGION_COMP_Z_TOL + 2.0 * driver_rec["used_toe_lowering"]
    if judge_rec["reg_comp_missing"] > 0:
        return "wrong_shape", f"reg_comp_missing={judge_rec['reg_comp_missing']}", {}
    if judge_rec["max_reg_comp_z_err"] > reg_comp_tol:
        return (
            "wrong_shape",
            f"max_reg_comp_z_err={judge_rec['max_reg_comp_z_err']:.3e}>{reg_comp_tol:.1e}",
            {},
        )

    # 5c. Bidirectional CatchLine vs SlopeRegion border agreement (limit 1e-5 m)
    if judge_rec["catch_missing_reg_border"] > 0:
        return "wrong_toe_or_catch", f"catch_missing_reg_border={judge_rec['catch_missing_reg_border']}", {}
    if judge_rec["max_catch_to_reg_border_err"] > SLOPE_CATCH_BORDER_TOL:
        return (
            "wrong_toe_or_catch",
            f"max_catch_to_reg_border_err={judge_rec['max_catch_to_reg_border_err']:.3e}>{SLOPE_CATCH_BORDER_TOL:.1e}",
            {},
        )
    if judge_rec["reg_border_missing_catch"] > 0:
        return "wrong_toe_or_catch", f"reg_border_missing_catch={judge_rec['reg_border_missing_catch']}", {}
    if judge_rec["max_reg_border_to_catch_err"] > SLOPE_CATCH_BORDER_TOL:
        return (
            "wrong_toe_or_catch",
            f"max_reg_border_to_catch_err={judge_rec['max_reg_border_to_catch_err']:.3e}>{SLOPE_CATCH_BORDER_TOL:.1e}",
            {},
        )

    # 6. Independent cut & fill volume verification (plus overlay area conservation sanity check)
    if judge_rec["overlay_area_rel_err"] > 1e-4:
        return "not_judged", f"overlay_area_mismatch:{judge_rec['overlay_area_rel_err']:.3e}", {}

    drv_cut = float(driver_rec["cut_volume"])
    drv_fill = float(driver_rec["fill_volume"])
    drv_vol = float(driver_rec["volume"])
    drv_psum = float(driver_rec["piece_vol_sum"])
    ref_cut = float(judge_rec["ref_cut_vol"])
    ref_fill = float(judge_rec["ref_fill_vol"])

    cut_abs = abs(drv_cut - ref_cut)
    fill_abs = abs(drv_fill - ref_fill)
    cut_rel = cut_abs / max(ref_cut, drv_cut, 1e-9)
    fill_rel = fill_abs / max(ref_fill, drv_fill, 1e-9)
    psum_abs = abs(drv_psum - (drv_cut + drv_fill))
    vol_abs = abs(drv_vol - (drv_cut + drv_fill))
    diag = {
        "cut_vol_abs_err": cut_abs,
        "cut_vol_rel_err": cut_rel,
        "fill_vol_abs_err": fill_abs,
        "fill_vol_rel_err": fill_rel,
    }

    if cut_abs > SLOPE_VOL_ABS_TOL and cut_rel > SLOPE_VOL_REL_TOL:
        return "wrong_volume", f"cut_vol:drv={drv_cut:.4f}!=ref={ref_cut:.4f}(rel={cut_rel:.4f})", diag
    if fill_abs > SLOPE_VOL_ABS_TOL and fill_rel > SLOPE_VOL_REL_TOL:
        return "wrong_volume", f"fill_vol:drv={drv_fill:.4f}!=ref={ref_fill:.4f}(rel={fill_rel:.4f})", diag
    if psum_abs > max(SLOPE_VOL_ABS_TOL, 1e-6 * max(1.0, drv_cut + drv_fill)):
        return "wrong_volume", f"piece_sum={drv_psum:.4f}!=cut+fill={drv_cut + drv_fill:.4f}", diag
    if vol_abs > max(SLOPE_VOL_ABS_TOL, 1e-6 * max(1.0, drv_cut + drv_fill)):
        return "wrong_volume", f"volume={drv_vol:.4f}!=cut+fill={drv_cut + drv_fill:.4f}", diag

    return "right", "ok", diag


def _run_subprocess_json(cmd, timeout_s):
    t0 = time.perf_counter()
    try:
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        return None, (time.perf_counter() - t0) * 1000.0, True, False, "timeout"
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    stdout_txt = proc.stdout.decode("utf-8", errors="replace").strip()
    stderr_txt = proc.stderr.decode("utf-8", errors="replace").strip()
    if proc.returncode != 0:
        parsed = None
        if stdout_txt:
            try:
                parsed = json.loads(stdout_txt.splitlines()[-1])
            except Exception:
                parsed = None
        return parsed, elapsed_ms, False, True, (stderr_txt or stdout_txt)[:300]
    if not stdout_txt:
        return None, elapsed_ms, False, True, "empty_stdout"
    try:
        return json.loads(stdout_txt.splitlines()[-1]), elapsed_ms, False, False, ""
    except Exception as exc:
        return None, elapsed_ms, False, True, f"bad_json:{exc}"


def run_selfcheck():
    if not os.path.exists(DRIVER_DLL) or not os.path.exists(JUDGE_BIN):
        raise RuntimeError("Driver DLL or judge binary not built; build both before selfcheck")

    # 1. C++ selftest (integrator vs quadrature, 2D overlay split, 2D overlap, terraced bowl merge tree)
    st, _, to, cr, err = _run_subprocess_json([JUDGE_BIN, "selftest"], 30.0)
    if to or cr or not st or not st.get("selftest_ok"):
        raise RuntimeError(f"C++ judge selftest failed: {err}")

    with tempfile.TemporaryDirectory(prefix="g3tb_sc_") as td:
        # 2. Basins canary: 21x21 double-bowl + flat-bottom TIN
        z_bowl = []
        for j in range(21):
            row = []
            for i in range(21):
                d1 = math.hypot(i - 6, j - 10)
                d2 = math.hypot(i - 14, j - 10)
                z = 10.0
                if d1 < 4.0:
                    z = min(z, 4.0 + 1.5 * d1)
                if d2 < 4.0:
                    z = min(z, 6.0 if d2 <= 1.5 else 6.0 + 1.6 * (d2 - 1.5))
                if 8 <= i <= 12 and j == 10:
                    z = min(z, 8.5)  # saddle connecting the two bowls at 8.5
                row.append(z)
            z_bowl.append(row)
        bv, bt = build_grid_tin(z_bowl, 0.0, 0.0, 1.0)
        bowl_tin = os.path.join(td, "canary_bowl.g3tb")
        write_g3tb(bowl_tin, bv, bt)
        bowl_drv_json = os.path.join(td, "canary_basins.json")
        _, _, dto, dcr, derr = _run_subprocess_json(["dotnet", DRIVER_DLL, "basins", bowl_tin, bowl_drv_json], 30.0)
        if dto or dcr:
            raise RuntimeError(f"Basins canary driver failed: {derr}")
        with open(bowl_drv_json, "r", encoding="utf-8") as bf:
            drv_b = json.load(bf)
        ref_b, _, jto, jcr, jerr = _run_subprocess_json([JUDGE_BIN, "basins", bowl_tin], 30.0)
        if jto or jcr or not ref_b:
            raise RuntimeError(f"Basins canary judge failed: {jerr}")
        vb, db, bdiag = classify_basins_verdict(drv_b, ref_b)
        if vb != "right" or ref_b["ref_closed_leaf_count"] < 2:
            raise RuntimeError(f"Basins canary expected right with >=2 closed leaves, got {vb} ({db}), ref={ref_b}")

        # 3. Slopes canary: 41x41 flat/tilted terrain with cut_pad, fill_pad, and auto_open
        z_flat = [[100.0 for _ in range(41)] for _ in range(41)]
        z_tilt = [[100.0 + 0.1 * (i - 20) for i in range(41)] for _ in range(41)]
        slope_canary = {}
        saved_cut_files = None
        for scen, z_grid in (("cut_pad", z_flat), ("fill_pad", z_flat), ("auto_open", z_tilt)):
            sv, st_tris = build_grid_tin(z_grid, 350000.0, 5680000.0, 1.0)
            tin_p = os.path.join(td, f"canary_{scen}.g3tb")
            write_g3tb(tin_p, sv, st_tris)
            patch = {"z_rows": z_grid, "x0": 350000.0, "y0": 5680000.0, "step": 1.0}
            spec = build_slope_spec(patch, scen, local_frame=True)
            # Shrink pad/polyline slightly for 41x41 canary so plenty of daylight margin
            if scen in ("cut_pad", "fill_pad"):
                z_pad = 96.0 if scen == "cut_pad" else 104.0
                spec["points"] = [
                    [350015.0, 5680015.0, z_pad],
                    [350025.0, 5680015.0, z_pad],
                    [350025.0, 5680025.0, z_pad],
                    [350015.0, 5680025.0, z_pad],
                ]
            else:
                spec["points"] = [
                    [350012.0, 5680019.0, 100.0],
                    [350020.0, 5680021.0, 100.0],
                    [350028.0, 5680019.0, 100.0],
                ]
            spec_p = os.path.join(td, f"spec_{scen}.json")
            reg_p = os.path.join(td, f"reg_{scen}.g3tb")
            comp_p = os.path.join(td, f"comp_{scen}.g3tb")
            catch_p = os.path.join(td, f"catch_{scen}.bin")
            with open(spec_p, "w", encoding="utf-8") as f:
                json.dump(spec, f)
            drec, _, dto, dcr, derr = _run_subprocess_json(
                ["dotnet", DRIVER_DLL, "slope", tin_p, spec_p, reg_p, comp_p, catch_p], 30.0
            )
            if dto or dcr or not drec:
                raise RuntimeError(f"Slope canary {scen} driver failed: {derr}")
            jrec, _, jto, jcr, jerr = _run_subprocess_json(
                [
                    JUDGE_BIN, "slope", tin_p, spec_p, reg_p, comp_p, catch_p,
                    repr(drec["used_origin_x"]), repr(drec["used_origin_y"]),
                ],
                30.0,
            )
            if jto or jcr or not jrec:
                raise RuntimeError(f"Slope canary {scen} judge failed: {jerr}")
            vs, ds, sdiag = classify_slope_verdict(drec, jrec, tolerance=spec["tolerance"])
            if vs != "right":
                raise RuntimeError(f"Slope canary {scen} expected right, got {vs} ({ds}); drec={drec} jrec={jrec}")
            # Analytical volume check on cut_pad: 10x10 pad lowered 4 m at 1:1.5 -> 4*(4*10*6/2) + pi/3*36*4 = 480 + 48*pi = 630.7964
            if scen == "cut_pad":
                analytic_cut = 480.0 + 48.0 * math.pi
                if abs(jrec["ref_cut_vol"] - analytic_cut) / analytic_cut > 0.01:
                    raise RuntimeError(f"Canary cut_pad volume {jrec['ref_cut_vol']} disagrees with analytical {analytic_cut}")
                saved_cut_files = (tin_p, spec_p, reg_p, comp_p, catch_p, drec, spec)
            slope_canary[scen] = {
                "verdict": vs,
                "cut_vol": drec["cut_volume"],
                "ref_cut_vol": jrec["ref_cut_vol"],
                "fill_vol": drec["fill_volume"],
                "ref_fill_vol": jrec["ref_fill_vol"],
                "max_slope_ratio": jrec["max_slope_ratio_vs_spec"],
                "max_catch_err": jrec["max_catch_terrain_err"],
                "oracle_max_z_err": jrec["oracle_max_z_err"],
            }

        # 3b. Independent check_daylight canary: one daylighting spec (False) and one boundary-exiting spec (True)
        tin_p0, spec_p0, _, _, _, _, base_spec0 = saved_cut_files
        dl_ok, _, dlto, dlcr, dlerr = _run_subprocess_json(
            [JUDGE_BIN, "check_daylight", tin_p0, spec_p0, repr(350000.0), repr(5680000.0)], 30.0
        )
        if dlto or dlcr or not dl_ok or dl_ok.get("oracle_reaches_boundary") is not False:
            raise RuntimeError(f"check_daylight daylighting canary failed: {dl_ok} ({dlerr})")
        spec_noday = json.loads(json.dumps(base_spec0))
        spec_noday["points"] = [[x, y, 60.0] for x, y, _ in spec_noday["points"]]  # 40 m deep cut at 1:1.5 needs 60 m > 15 m margin
        spec_noday_p = os.path.join(td, "spec_canary_nodaylight.json")
        with open(spec_noday_p, "w", encoding="utf-8") as f:
            json.dump(spec_noday, f)
        dl_nd, _, dlto, dlcr, dlerr = _run_subprocess_json(
            [JUDGE_BIN, "check_daylight", tin_p0, spec_noday_p, repr(350000.0), repr(5680000.0)], 30.0
        )
        if dlto or dlcr or not dl_nd or dl_nd.get("oracle_reaches_boundary") is not True:
            raise RuntimeError(f"check_daylight boundary-exit canary failed: {dl_nd} ({dlerr})")

        # 4. 24 Planted Wrong Results through real judge_terrain + classify_*_verdict
        planted_results = []

        def check_planted_basins(name, mut_drv, expected):
            v, det, _ = classify_basins_verdict(mut_drv, ref_b)
            if v != expected:
                raise RuntimeError(f"Planted {name} expected {expected}, got {v} ({det})")
            planted_results.append({"name": name, "expected": expected, "got": v, "detail": det})

        # P01-P05: Basins planted errors
        b1 = json.loads(json.dumps(drv_b)); b1["leaf_count"] += 1
        check_planted_basins("P01_wrong_leaf_count", b1, "wrong_basins")

        b2 = json.loads(json.dumps(drv_b)); b2["closed_nodes"].pop()
        check_planted_basins("P02_wrong_closed_count", b2, "wrong_basins")

        b3 = json.loads(json.dumps(drv_b)); b3["closed_nodes"][0]["spill_level"] += 0.01
        check_planted_basins("P03_wrong_spill_height", b3, "wrong_basins")

        b4 = json.loads(json.dumps(drv_b)); b4["closed_nodes"][0]["capacity"] *= 1.05
        check_planted_basins("P04_wrong_basin_volume", b4, "wrong_basins")

        b5 = json.loads(json.dumps(drv_b)); b5["closed_nodes"][0]["area_spill"] *= 1.05
        check_planted_basins("P05_wrong_basin_area", b5, "wrong_basins")

        # P06-P14: Slopes mesh/volume/catch planted errors on flat cut_pad canary
        tin_p, spec_p, reg_p, comp_p, catch_p, base_drec, base_spec = saved_cut_files
        rv0, rt0, rg0 = read_g3tb(reg_p)
        cv0, ct0, _ = read_g3tb(comp_p)
        cl0 = read_catch_bin(catch_p)
        ox_s, oy_s = repr(base_drec["used_origin_x"]), repr(base_drec["used_origin_y"])

        def check_planted_slope(name, tp, sp, rp, cp, kp, drec_use, tol_use, ox_use, oy_use, expected):
            jr, _, jto, jcr, jerr = _run_subprocess_json(
                [JUDGE_BIN, "slope", tp, sp, rp, cp, kp, repr(float(ox_use)), repr(float(oy_use))], 30.0
            )
            if jto or jcr or not jr:
                raise RuntimeError(f"Planted {name} judge execution failed: {jerr}")
            v, det, _ = classify_slope_verdict(drec_use, jr, tolerance=tol_use)
            if v != expected:
                raise RuntimeError(f"Planted {name} expected {expected}, got {v} ({det}); judge={jr}")
            planted_results.append({"name": name, "expected": expected, "got": v, "detail": det})

        def check_planted_cut(name, rp, cp, kp, drec_use, expected):
            check_planted_slope(
                name, tin_p, spec_p, rp, cp, kp, drec_use, base_spec["tolerance"],
                base_drec["used_origin_x"], base_drec["used_origin_y"], expected,
            )

        # P06: Steep slope triangle (raise the highest vertex of triangle 0 in SlopeRegion by +2.0 m -> violates 1:1.5)
        rv_steep = list(rv0)
        t_first = rt0[0]
        v_hi = max(t_first, key=lambda idx_v: rv_steep[idx_v][2])
        vx, vy, vz = rv_steep[v_hi]
        rv_steep[v_hi] = (vx, vy, vz + 2.0)
        p_reg_steep = os.path.join(td, "p06_reg.g3tb")
        write_g3tb(p_reg_steep, rv_steep, rt0, rg0)
        check_planted_cut("P06_steep_slope_tri", p_reg_steep, comp_p, catch_p, base_drec, "wrong_slope_angle")

        # P07: Inverted slope triangle (flip winding of one triangle in SlopeRegion)
        rt_inv = list(rt0)
        a, b, c = rt_inv[0]
        rt_inv[0] = (a, c, b)
        p_reg_inv = os.path.join(td, "p07_reg.g3tb")
        write_g3tb(p_reg_inv, rv0, rt_inv, rg0)
        check_planted_cut("P07_inverted_slope_tri", p_reg_inv, comp_p, catch_p, base_drec, "wrong_slope_angle")

        # P08: Catch line lifted off terrain (+1.0 m)
        cl_bad = [(cl, [(x, y, z + 1.0) for x, y, z in pts]) for cl, pts in cl0]
        p_catch_bad = os.path.join(td, "p08_catch.bin")
        write_catch_bin(p_catch_bad, cl_bad)
        check_planted_cut("P08_catch_off_terrain", reg_p, comp_p, p_catch_bad, base_drec, "wrong_toe_or_catch")

        # P09: Wrong cut volume (+15% misreported)
        d9 = dict(base_drec)
        d9["cut_volume"] *= 1.15
        d9["volume"] = d9["cut_volume"] + d9["fill_volume"]
        d9["piece_vol_sum"] = d9["volume"]
        check_planted_cut("P09_wrong_cut_volume", reg_p, comp_p, catch_p, d9, "wrong_volume")

        # P10: Piece volume sum disagrees with CutVolume + FillVolume
        d10 = dict(base_drec)
        d10["piece_vol_sum"] *= 0.80
        check_planted_cut("P10_wrong_piece_vol_sum", reg_p, comp_p, catch_p, d10, "wrong_volume")

        # P11: XY-overlapping triangle added to Composite
        cv_ov = list(cv0) + [(0.0, 0.0, 100.0), (1.0, 0.0, 100.0), (0.0, 1.0, 100.0)]
        ct_ov = list(ct0) + [(len(cv0), len(cv0) + 1, len(cv0) + 2)]
        p_comp_ov = os.path.join(td, "p11_comp.g3tb")
        write_g3tb(p_comp_ov, cv_ov, ct_ov)
        check_planted_cut("P11_xy_overlap_composite", reg_p, p_comp_ov, catch_p, base_drec, "wrong_shape")

        # P12: Interior crack / missing triangle deleted from Composite
        p_comp_hole = os.path.join(td, "p12_comp.g3tb")
        write_g3tb(p_comp_hole, cv0, ct0[:-1])
        check_planted_cut("P12_missing_tri_crack_composite", reg_p, p_comp_hole, catch_p, base_drec, "wrong_shape")

        # P13: NaN coordinate in Composite
        cv_nan = list(cv0)
        cv_nan[0] = (float("nan"), cv_nan[0][1], cv_nan[0][2])
        p_comp_nan = os.path.join(td, "p13_comp.g3tb")
        write_g3tb(p_comp_nan, cv_nan, ct0)
        check_planted_cut("P13_nan_coord_composite", reg_p, p_comp_nan, catch_p, base_drec, "wrong_shape")

        # P14: Empty Composite mesh (0 triangles -> bbox_err is null in judge_terrain, must still classify as wrong_shape)
        p_comp_empty = os.path.join(td, "p14_comp.g3tb")
        write_g3tb(p_comp_empty, [], [])
        check_planted_cut("P14_empty_composite", reg_p, p_comp_empty, catch_p, base_drec, "wrong_shape")

        # P15-P24: Ordered-slope planted wrong results on an 81x81 smooth hill (sound slopes in the wrong place/side/height/ratio)
        hill_x0, hill_y0 = 350000.0, 5680000.0
        z_hill = [
            [100.0 + 4.0 * math.sin(i / 25.0) * math.cos(j / 25.0) + 0.08 * (i - 40.0) for i in range(81)]
            for j in range(81)
        ]
        hv, ht = build_grid_tin(z_hill, hill_x0, hill_y0, 1.0)
        hill_tin = os.path.join(td, "hill_81.g3tb")
        write_g3tb(hill_tin, hv, ht)
        hill_patch = {"z_rows": z_hill, "x0": hill_x0, "y0": hill_y0, "step": 1.0}

        def _solve_hill(tag, spec_dict):
            sp = os.path.join(td, f"hill_spec_{tag}.json")
            rp = os.path.join(td, f"hill_reg_{tag}.g3tb")
            cp = os.path.join(td, f"hill_comp_{tag}.g3tb")
            kp = os.path.join(td, f"hill_catch_{tag}.bin")
            with open(sp, "w", encoding="utf-8") as sf:
                json.dump(spec_dict, sf)
            dr, _, dto, dcr, derr = _run_subprocess_json(
                ["dotnet", DRIVER_DLL, "slope", hill_tin, sp, rp, cp, kp], 30.0
            )
            if dto or dcr or not dr or not dr.get("ok") or dr.get("status") != "Success":
                raise RuntimeError(f"Hill planted driver {tag} failed: {derr} {dr}")
            return sp, rp, cp, kp, dr

        # Honest fills whose terrain has a ridge just above the slope, diagonal to the judge's grid, with a hollow of 0.6 m behind it: the slope
        # ends at the ridge. 7 mm high it is 2 cm wide, and the judge must name the hollow as undecided; 6 cm high it is 10 cm wide, a flood
        # on 0.25 m cells steps over it and the finer grid must not. The design for a ridge 1 mm below the slope fills the hollow: against the
        # ground with the ridge of 7 mm it must pass too
        def ridge_z(x, y, height):
            dist = math.hypot(max(30 - x, 0, x - 50), max(30 - y, 0, y - 50))
            below = 0.0 if dist == 0 else 1.0 if dist < 12 and x - y < 10 else -1.0
            if x > 50 and x - y == 10 and dist < 12:
                below = -height
            elif 52 <= x <= 60 and x - y in (11, 12):
                below = 0.6
            return 100.0 if dist == 0 else 103.0 - 0.5 * dist - below

        ridge_canary = {}
        for height, built_for in ((0.007, 0.007), (0.06, 0.06), (0.007, -0.001)):
            z_ridge = [[ridge_z(x, y, height) for x in range(81)] for y in range(81)]
            ridge_tin = os.path.join(td, "ridge_81.g3tb")
            write_g3tb(ridge_tin, *build_grid_tin(z_ridge, hill_x0, hill_y0, 1.0))
            ridge_spec = build_slope_spec({"z_rows": z_ridge, "x0": hill_x0, "y0": hill_y0, "step": 1.0}, "fill_pad", local_frame=True)
            ridge_files = [os.path.join(td, f"ridge_{n}") for n in ("spec.json", "reg.g3tb", "comp.g3tb", "catch.bin")]
            with open(ridge_files[0], "w", encoding="utf-8") as sf:
                json.dump(ridge_spec, sf)
            built_tin = os.path.join(td, "ridge_built_81.g3tb")
            write_g3tb(built_tin, *build_grid_tin([[ridge_z(x, y, built_for) for x in range(81)] for y in range(81)], hill_x0, hill_y0, 1.0))
            dr = _run_subprocess_json(["dotnet", DRIVER_DLL, "slope", built_tin] + ridge_files, 30.0)[0]
            if not dr or dr.get("status") != "Success":
                raise RuntimeError(f"Ridge canary: the driver failed: {dr}")
            jr = _run_subprocess_json([JUDGE_BIN, "slope", ridge_tin] + ridge_files + [repr(dr["used_origin_x"]), repr(dr["used_origin_y"])], 60.0)[0]
            if jr and built_for != height:      # (the driver's volumes are against its own ground)
                cut, fill = jr["ref_cut_vol"], jr["ref_fill_vol"]
                dr.update(cut_volume=cut, fill_volume=fill, volume=cut + fill, piece_vol_sum=cut + fill)
            verdict = classify_slope_verdict(dr, jr, tolerance=ridge_spec["tolerance"])[:2] if jr else ("judge failed", "")
            if verdict[0] != "right" or (jr["oracle_undecided_vol"] > 1.0) != (height < 0.01) or (dr["fill_volume"] > jr["oracle_fill_vol"] + 5.0) != (built_for < 0):
                raise RuntimeError(f"Ridge canary {height}, built for {built_for}: expected right, got {verdict}, undecided volume {jr and jr['oracle_undecided_vol']}")
            ridge_canary[height if built_for == height else f"{height}, built for {built_for}"] = {"fill_volume": dr["fill_volume"], "oracle_fill_volume": jr["oracle_fill_vol"], "undecided_volume": jr["oracle_undecided_vol"]}

        # A basin with level ground exactly at half its depth, at heights whose mean is not a double: the judge must take the level that the
        # library was asked for
        z_level = [[{0: 134.08, 1: 134.38, 2: 134.38, 3: 134.68}.get(max(abs(x - 5), abs(y - 5)), 134.0) for x in range(11)] for y in range(11)]
        level_tin, level_json = os.path.join(td, "level.g3tb"), os.path.join(td, "level.json")
        write_g3tb(level_tin, *build_grid_tin(z_level, 0.0, 0.0, 1.0))
        _run_subprocess_json(["dotnet", DRIVER_DLL, "basins", level_tin, level_json], 30.0)
        with open(level_json, "r", encoding="utf-8") as lf:
            level_verdict = classify_basins_verdict(json.load(lf), _run_subprocess_json([JUDGE_BIN, "basins", level_tin], 30.0)[0])[:2]
        if level_verdict[0] != "right":
            raise RuntimeError(f"Level ground canary expected right, got {level_verdict}")

        hill_honest = {}
        for scen in SLOPE_SCENARIOS:
            sp_dict = build_slope_spec(hill_patch, scen, local_frame=True)
            sp, rp, cp, kp, dr = _solve_hill(f"honest_{scen}", sp_dict)
            jr, _, jto, jcr, jerr = _run_subprocess_json(
                [JUDGE_BIN, "slope", hill_tin, sp, rp, cp, kp, repr(dr["used_origin_x"]), repr(dr["used_origin_y"])], 30.0
            )
            if jto or jcr or not jr:
                raise RuntimeError(f"Hill honest {scen} judge failed: {jerr}")
            vh, dh, _ = classify_slope_verdict(dr, jr, tolerance=sp_dict["tolerance"])
            if vh != "right":
                raise RuntimeError(f"Hill honest {scen} expected right, got {vh} ({dh}); jr={jr}")
            hill_honest[scen] = (sp_dict, sp, rp, cp, kp, dr)

        cut_spec, cut_sp, cut_rp, cut_cp, cut_kp, cut_dr = hill_honest["cut_pad"]
        fill_spec, fill_sp, fill_rp, fill_cp, fill_kp, fill_dr = hill_honest["fill_pad"]
        auto_spec, auto_sp, auto_rp, auto_cp, auto_kp, auto_dr = hill_honest["auto_open"]

        # P15: Nothing built (original terrain returned as Composite, empty SlopeRegion, empty CatchLines, volumes = 0)
        p15_reg = os.path.join(td, "p15_reg.g3tb")
        p15_catch = os.path.join(td, "p15_catch.bin")
        write_g3tb(p15_reg, [], [], [])
        write_catch_bin(p15_catch, [])
        p15_dr = dict(cut_dr, cut_volume=0.0, fill_volume=0.0, volume=0.0, piece_vol_sum=0.0, used_toe_lowering=0.0, used_origin_x=0.0, used_origin_y=0.0)
        check_planted_slope("P15_nothing_built_cut_pad", hill_tin, cut_sp, p15_reg, hill_tin, p15_catch, p15_dr, cut_spec["tolerance"], 0.0, 0.0, "wrong_shape")

        # P16: Toe moved 6 m to the side (real driver solves shifted spec, judged against original cut_pad order)
        s16 = json.loads(json.dumps(cut_spec))
        s16["points"] = [[x + 6.0, y, z] for x, y, z in s16["points"]]
        _, rp16, cp16, kp16, dr16 = _solve_hill("p16_shift", s16)
        check_planted_slope("P16_toe_shifted_6m_cut_pad", hill_tin, cut_sp, rp16, cp16, kp16, dr16, cut_spec["tolerance"], dr16["used_origin_x"], dr16["used_origin_y"], "wrong_toe_or_catch")

        # P17: Toe 2 m too high (real driver solves raised toe, judged against original fill_pad order)
        s17 = json.loads(json.dumps(fill_spec))
        s17["points"] = [[x, y, z + 2.0] for x, y, z in s17["points"]]
        _, rp17, cp17, kp17, dr17 = _solve_hill("p17_high", s17)
        check_planted_slope("P17_toe_2m_higher_fill_pad", hill_tin, fill_sp, rp17, cp17, kp17, dr17, fill_spec["tolerance"], dr17["used_origin_x"], dr17["used_origin_y"], "wrong_toe_or_catch")

        # P18: Slope built on the other side of closed cut_pad (Inside instead of Outside)
        s18 = json.loads(json.dumps(cut_spec))
        s18["side"] = "Inside"
        _, rp18, cp18, kp18, dr18 = _solve_hill("p18_inside", s18)
        check_planted_slope("P18_wrong_side_cut_pad", hill_tin, cut_sp, rp18, cp18, kp18, dr18, cut_spec["tolerance"], dr18["used_origin_x"], dr18["used_origin_y"], "wrong_shape")

        # P19: Slope built on the other side of open polyline (Right instead of Left)
        s19 = json.loads(json.dumps(auto_spec))
        s19["side"] = "Right"
        _, rp19, cp19, kp19, dr19 = _solve_hill("p19_right", s19)
        check_planted_slope("P19_wrong_side_auto_open", hill_tin, auto_sp, rp19, cp19, kp19, dr19, auto_spec["tolerance"], dr19["used_origin_x"], dr19["used_origin_y"], "wrong_shape")

        # P20: One toe point left out (3-point open polyline judged against 4-point auto_open order)
        s20 = json.loads(json.dumps(auto_spec))
        s20["points"] = s20["points"][:-1]
        _, rp20, cp20, kp20, dr20 = _solve_hill("p20_droppt", s20)
        check_planted_slope("P20_one_toe_pt_left_out_auto_open", hill_tin, auto_sp, rp20, cp20, kp20, dr20, auto_spec["tolerance"], dr20["used_origin_x"], dr20["used_origin_y"], "wrong_toe_or_catch")

        # P21: Slope three times as flat (ratio 4.5 instead of 1.5, judged against original auto_open order)
        s21 = json.loads(json.dumps(auto_spec))
        s21["slope_ratio"] = 4.5
        _, rp21, cp21, kp21, dr21 = _solve_hill("p21_flat", s21)
        check_planted_slope("P21_slope_3x_flatter_auto_open", hill_tin, auto_sp, rp21, cp21, kp21, dr21, auto_spec["tolerance"], dr21["used_origin_x"], dr21["used_origin_y"], "wrong_shape")

        # P22: Catch line missing on honest cut_pad
        p22_catch = os.path.join(td, "p22_catch.bin")
        write_catch_bin(p22_catch, [])
        check_planted_slope("P22_catch_line_missing_cut_pad", hill_tin, cut_sp, cut_rp, cut_cp, p22_catch, cut_dr, cut_spec["tolerance"], cut_dr["used_origin_x"], cut_dr["used_origin_y"], "wrong_toe_or_catch")

        # P23: Slope region missing on honest fill_pad
        p23_reg = os.path.join(td, "p23_reg.g3tb")
        write_g3tb(p23_reg, [], [], [])
        check_planted_slope("P23_slope_region_missing_fill_pad", hill_tin, fill_sp, p23_reg, fill_cp, fill_kp, fill_dr, fill_spec["tolerance"], fill_dr["used_origin_x"], fill_dr["used_origin_y"], "wrong_shape")

        # P24: Slope triangle at 1 + 5e-6 of specified gradient (must fail restored registered 1 + 1e-6 limit)
        rv24 = list(rv0)
        rt24 = list(rt0)
        rg24 = list(rg0) if rg0 is not None else [0] * len(rt0)
        base_i = len(rv24)
        dz_steep = (1.0 / base_spec["slope_ratio"]) * (1.0 + 5e-6)
        rv24.extend([(0.0, 0.0, 100.0), (1.0, 0.0, 100.0 + dz_steep), (0.0, 1.0, 100.0)])
        rt24.append((base_i, base_i + 1, base_i + 2))
        rg24.append(0)
        p24_reg = os.path.join(td, "p24_reg.g3tb")
        write_g3tb(p24_reg, rv24, rt24, rg24)
        check_planted_cut("P24_steep_slope_above_1e6", p24_reg, comp_p, catch_p, base_drec, "wrong_slope_angle")

        # P25-P33: Review #3820 round-2 planted wrong results on hill_81 across all three scenarios
        # (cut_pad, fill_pad, auto_open):
        #  - P25-P27: SlopeRegion half as steep as the surface it belongs to (honest Composite & CatchLines)
        #  - P28-P30: CatchLine replaced by a line in a corner of the terrain (on exact terrain Z)
        #  - P31-P33: Only the first three points of the CatchLine
        p_idx = 25
        for scen in SLOPE_SCENARIOS:
            sp_dict, sp, rp, cp, kp, dr = hill_honest[scen]
            ox, oy = dr["used_origin_x"], dr["used_origin_y"]

            # Half-steep SlopeRegion: halve (z - z_toe) on every vertex of the honest SlopeRegion
            # (preserves exact toe height and XY footprint, cuts gradient in half <= spec, disagrees with Composite)
            z_toe = float(sp_dict["points"][0][2])
            rv_h, rt_h, rg_h = read_g3tb(rp)
            rv_half = [(x, y, z_toe + 0.5 * (z - z_toe)) for (x, y, z) in rv_h]
            rp_half = os.path.join(td, f"p{p_idx}_half_{scen}.g3tb")
            write_g3tb(rp_half, rv_half, rt_h, rg_h)
            check_planted_slope(
                f"P{p_idx}_region_half_steep_{scen}",
                hill_tin, sp, rp_half, cp, kp, dr, sp_dict["tolerance"], ox, oy, "wrong_shape",
            )
            p_idx += 1

            # CatchLine replaced by a 4-point line in the (2..5, 2..5) corner of the terrain on exact terrain Z
            corner_pts = [
                (hill_x0 + 2.0 - ox, hill_y0 + 2.0 - oy, z_hill[2][2]),
                (hill_x0 + 3.0 - ox, hill_y0 + 2.0 - oy, z_hill[2][3]),
                (hill_x0 + 4.0 - ox, hill_y0 + 2.0 - oy, z_hill[2][4]),
                (hill_x0 + 5.0 - ox, hill_y0 + 2.0 - oy, z_hill[2][5]),
            ]
            kp_corner = os.path.join(td, f"p{p_idx}_corner_{scen}.bin")
            write_catch_bin(kp_corner, [(False, corner_pts)])
            check_planted_slope(
                f"P{p_idx}_catch_in_corner_{scen}",
                hill_tin, sp, rp, cp, kp_corner, dr, sp_dict["tolerance"], ox, oy, "wrong_toe_or_catch",
            )
            p_idx += 1

            # CatchLine truncated to only the first 3 points of the first catch line
            orig_catches = read_catch_bin(kp)
            first_pts = orig_catches[0][1][:3]
            kp_trunc = os.path.join(td, f"p{p_idx}_first3_{scen}.bin")
            write_catch_bin(kp_trunc, [(False, first_pts)])
            check_planted_slope(
                f"P{p_idx}_catch_first_3_pts_{scen}",
                hill_tin, sp, rp, cp, kp_trunc, dr, sp_dict["tolerance"], ox, oy, "wrong_toe_or_catch",
            )
            p_idx += 1

        # P34-P37: Review #3820 round-3 planted wrong results on hill_81:
        #  - P34-P36: one extra two-point catch line crossing the region between two real catch points (all 3 scenarios)
        #  - P37: auto_open open catch lines marked closed=True (adds closing chords across the region)
        for scen in SLOPE_SCENARIOS:
            sp_dict, sp, rp, cp, kp, dr = hill_honest[scen]
            ox, oy = dr["used_origin_x"], dr["used_origin_y"]
            orig_catches = read_catch_bin(kp)
            longest_closed, longest_pts = max(orig_catches, key=lambda item: len(item[1]))
            other_i = (len(longest_pts) // 2) if longest_closed else (len(longest_pts) - 1)
            extra_chord = (False, [longest_pts[0], longest_pts[other_i]])
            kp_chord = os.path.join(td, f"p{p_idx}_extra_chord_{scen}.bin")
            write_catch_bin(kp_chord, list(orig_catches) + [extra_chord])
            check_planted_slope(
                f"P{p_idx}_catch_extra_chord_{scen}",
                hill_tin, sp, rp, cp, kp_chord, dr, sp_dict["tolerance"], ox, oy, "wrong_toe_or_catch",
            )
            p_idx += 1

        ao_spec, ao_sp, ao_rp, ao_cp, ao_kp, ao_dr = hill_honest["auto_open"]
        ao_orig_catches = read_catch_bin(ao_kp)
        kp_closed_ao = os.path.join(td, f"p{p_idx}_open_marked_closed_auto_open.bin")
        write_catch_bin(kp_closed_ao, [(True, pts) for (_, pts) in ao_orig_catches])
        check_planted_slope(
            f"P{p_idx}_catch_open_marked_closed_auto_open",
            hill_tin, ao_sp, ao_rp, ao_cp, kp_closed_ao, ao_dr, ao_spec["tolerance"],
            ao_dr["used_origin_x"], ao_dr["used_origin_y"], "wrong_toe_or_catch",
        )
        p_idx += 1

    return {
        "selftest_ok": True,
        "basins_canary": {"verdict": vb, "closed_leaves": ref_b["ref_closed_leaf_count"], **bdiag},
        "slopes_canary": slope_canary,
        "daylight_canary": {
            "daylighting_reaches_boundary": dl_ok["oracle_reaches_boundary"],
            "nodaylight_reaches_boundary": dl_nd["oracle_reaches_boundary"],
        },
        "ridge_canary": ridge_canary,
        "level_ground_canary": level_verdict[0],
        "planted_count": len(planted_results),
        "planted": planted_results,
    }


def _download_one(url, dst):
    if os.path.exists(dst) and os.path.getsize(dst) > 0:
        return True
    tmp = dst + ".part"
    for attempt in range(4):
        try:
            with urllib.request.urlopen(url, timeout=60) as r, open(tmp, "wb") as w:
                while True:
                    chunk = r.read(1 << 18)
                    if not chunk:
                        break
                    w.write(chunk)
            os.replace(tmp, dst)
            return True
        except Exception:
            if os.path.exists(tmp):
                try:
                    os.remove(tmp)
                except OSError:
                    pass
            if attempt == 3:
                return False
            time.sleep(2 ** attempt)
    return False


def cmd_fetch(args):
    cases_path = os.path.join(args.data_dir, "cases_terrain.jsonl")
    tiles_dir = os.path.join(args.data_dir, "tiles")
    os.makedirs(tiles_dir, exist_ok=True)
    with open(cases_path, "r", encoding="utf-8") as f:
        cases = [json.loads(line) for line in f if line.strip()]
    if args.splits:
        allowed = set(args.splits.split(","))
        cases = [c for c in cases if c["split"] in allowed]
    manifest = _load_sample_manifest()
    manifest_shas = manifest.get("tiles_sha256", {}) if isinstance(manifest, dict) else {}
    tile_expected = {}
    for c in cases:
        tname = c.get("tile_name")
        if tname:
            tile_expected[tname] = c.get("tile_sha256") or manifest_shas.get(tname)
    tile_names = sorted(tile_expected.keys())

    def dl(name):
        dst = os.path.join(tiles_dir, name)
        good = _download_one(f"{NRW_DGM1_BASE}/{name}", dst)
        if not good:
            return name, False, "download_failed"
        try:
            _verify_tile_sha256(dst, tile_expected.get(name))
        except RuntimeError as exc:
            return name, False, str(exc)
        return name, True, ""

    ok = 0
    failed = []
    with ThreadPoolExecutor(max_workers=8) as ex:
        for name, good, err in ex.map(dl, tile_names):
            if good:
                ok += 1
            else:
                failed.append((name, err))
    print(f"Fetched & verified {ok}/{len(tile_names)} NRW DGM1 tiles (failed: {len(failed)})")
    for name, err in failed[:10]:
        print(f"  FAILED {name}: {err}")
    return 0 if not failed else 1


def _load_existing_rows(out_path, current_prov, expected_split=None):
    done = set()
    if not os.path.exists(out_path):
        return done
    with open(out_path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            if expected_split is not None and row.get("split") != expected_split:
                raise RuntimeError(
                    f"Split mismatch on resume in {out_path} line {lineno}: "
                    f"file={row.get('split')} != current={expected_split}."
                )
            for k in ("library_commit", "harness_sha256", "driver_sha256", "judge_cpp_sha256", "library_dll_sha256"):
                if row.get(k) != current_prov.get(k):
                    raise RuntimeError(
                        f"Provenance mismatch on resume in {out_path} line {lineno} for {k}: "
                        f"file={row.get(k)} != current={current_prov.get(k)}."
                    )
            done.add((row["idx"], row["mode"]))
    return done


def _alarm_handler(_signum, _frame):
    raise _CaseTimeout("wall_clock_case_timeout")


def cmd_run(args):
    if not os.path.exists(DRIVER_DLL) or not os.path.exists(JUDGE_BIN):
        raise RuntimeError("Driver DLL or judge binary missing; build first")

    prov = _compute_provenance()
    if not args.skip_canary:
        sc = run_selfcheck()
        print(f"Selfcheck + canaries OK: {sc['planted_count']} planted checks, basins + 3/3 slope + daylight canaries passed.")

    cases_path = os.path.join(args.data_dir, "cases_terrain.jsonl")
    tiles_dir = os.path.join(args.data_dir, "tiles")
    with open(cases_path, "r", encoding="utf-8") as f:
        cases = [json.loads(line) for line in f if line.strip()]
    cases = [c for c in cases if c["split"] == args.split]
    if args.limit > 0:
        cases = cases[: args.limit]

    manifest = _load_sample_manifest()
    manifest_shas = manifest.get("tiles_sha256", {}) if isinstance(manifest, dict) else {}

    out_path = args.out
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    done = _load_existing_rows(out_path, prov, expected_split=args.split) if args.resume else set()
    if not args.resume and os.path.exists(out_path):
        os.remove(out_path)

    modes = args.modes.split(",") if args.modes else ALL_MODES
    driver_to = args.driver_timeout
    judge_to = args.judge_timeout

    t_start = time.perf_counter()
    completed = 0
    with open(out_path, "a", encoding="utf-8") as out_f, tempfile.TemporaryDirectory(prefix="g3tb_run_") as td:
        for c in cases:
            idx = c["idx"]
            if all((idx, m) in done for m in modes):
                completed += len(modes)
                continue

            patch = None
            patch_err = ""
            if c["tile_name"] is None:
                patch = make_synthetic_stress_patch(c["kind"])
            else:
                tif_path = os.path.join(tiles_dir, c["tile_name"])
                if not os.path.exists(tif_path):
                    patch_err = "tile_missing"
                else:
                    expected_sha = c.get("tile_sha256") or manifest_shas.get(c["tile_name"])
                    _verify_tile_sha256(tif_path, expected_sha)
                    patch, patch_err = load_geotiff_patch(tif_path, PATCH_CELLS, c.get("quantize_step", 0.0))

            tin_path = os.path.join(td, f"tin_{idx}.g3tb")
            z_min = z_max = None
            if patch is not None:
                verts, tris = build_grid_tin(patch["z_rows"], patch["x0"], patch["y0"], patch["step"])
                write_g3tb(tin_path, verts, tris)
                flat_zs = [z for row in patch["z_rows"] for z in row]
                z_min, z_max = min(flat_zs), max(flat_zs)

            for mode in modes:
                if (idx, mode) in done:
                    completed += 1
                    continue

                dto = False
                dcr = False
                jfail = False
                drec = None
                jrec = None
                daylight_rec = None
                d_wall_ms = 0.0
                j_wall_ms = 0.0
                err_msg = patch_err if patch is None else ""
                verdict = "not_judged"
                detail = ""
                extra_diag = {}
                slope_tol = 0.05

                if patch is not None:
                    old_handler = None
                    in_judge_phase = False
                    case_budget = int(math.ceil(driver_to + judge_to + 15.0))
                    try:
                        if hasattr(signal, "SIGALRM"):
                            old_handler = signal.signal(signal.SIGALRM, _alarm_handler)
                            signal.alarm(case_budget)

                        if mode == "basins":
                            out_bjson = os.path.join(td, f"basins_{idx}.json")
                            if os.path.exists(out_bjson):
                                os.remove(out_bjson)
                            d_short, d_wall_ms, dto, dcr, derr = _run_subprocess_json(
                                ["dotnet", DRIVER_DLL, "basins", tin_path, out_bjson], driver_to
                            )
                            if derr:
                                err_msg = derr
                            if not dto and not dcr:
                                if os.path.exists(out_bjson):
                                    try:
                                        with open(out_bjson, "r", encoding="utf-8") as bf:
                                            drec = json.load(bf)
                                    except (OSError, json.JSONDecodeError) as exc:
                                        dcr = True
                                        err_msg = f"bad_basins_json:{exc}"
                                else:
                                    drec = d_short
                                if not dcr:
                                    in_judge_phase = True
                                    jrec, j_wall_ms, jto, jcr, jerr = _run_subprocess_json(
                                        [JUDGE_BIN, "basins", tin_path], judge_to
                                    )
                                    if jto or jcr or not jrec:
                                        jfail = True
                                        err_msg = "judge_timeout" if jto else (jerr or "judge_failed")
                        else:
                            spec = build_slope_spec(patch, mode, local_frame=c.get("local_frame", True))
                            slope_tol = spec["tolerance"]
                            spec_p = os.path.join(td, f"spec_{idx}_{mode}.json")
                            reg_p = os.path.join(td, f"reg_{idx}_{mode}.g3tb")
                            comp_p = os.path.join(td, f"comp_{idx}_{mode}.g3tb")
                            catch_p = os.path.join(td, f"catch_{idx}_{mode}.bin")
                            for p_rm in (reg_p, comp_p, catch_p):
                                if os.path.exists(p_rm):
                                    os.remove(p_rm)
                            with open(spec_p, "w", encoding="utf-8") as sf:
                                json.dump(spec, sf)
                            drec, d_wall_ms, dto, dcr, derr = _run_subprocess_json(
                                ["dotnet", DRIVER_DLL, "slope", tin_path, spec_p, reg_p, comp_p, catch_p], driver_to
                            )
                            if derr:
                                err_msg = derr
                            if not dto and not dcr and isinstance(drec, dict) and drec.get("ok") and drec.get("status") == "Success" and drec.get("is_complete") is True:
                                in_judge_phase = True
                                if not (os.path.exists(reg_p) and os.path.exists(comp_p) and os.path.exists(catch_p)):
                                    jfail = True
                                    err_msg = "missing_slope_outputs"
                                elif not (_is_finite_number(drec.get("used_origin_x")) and _is_finite_number(drec.get("used_origin_y"))):
                                    jfail = True
                                    err_msg = "non_finite_used_origin"
                                else:
                                    jrec, j_wall_ms, jto, jcr, jerr = _run_subprocess_json(
                                        [
                                            JUDGE_BIN, "slope", tin_path, spec_p, reg_p, comp_p, catch_p,
                                            repr(float(drec["used_origin_x"])), repr(float(drec["used_origin_y"])),
                                        ],
                                        judge_to,
                                    )
                                    if jto or jcr or not jrec:
                                        jfail = True
                                        err_msg = "judge_timeout" if jto else (jerr or "judge_failed")
                            elif not dto and not dcr and isinstance(drec, dict) and drec.get("status") == "NoDaylight":
                                in_judge_phase = True
                                daylight_rec, j_wall_ms, jto, jcr, jerr = _run_subprocess_json(
                                    [
                                        JUDGE_BIN, "check_daylight", tin_path, spec_p,
                                        repr(float(patch["x0"])), repr(float(patch["y0"])),
                                    ],
                                    judge_to,
                                )
                                if jto or jcr or not daylight_rec:
                                    daylight_rec = None
                                    if not err_msg:
                                        err_msg = "daylight_check_timeout" if jto else (jerr or "daylight_check_failed")
                    except _CaseTimeout:
                        if in_judge_phase:
                            jfail = True
                            err_msg = "wall_clock_judge_timeout"
                        else:
                            dto = True
                            err_msg = "wall_clock_case_timeout"
                    finally:
                        if hasattr(signal, "SIGALRM"):
                            signal.alarm(0)
                            if old_handler is not None:
                                signal.signal(signal.SIGALRM, old_handler)

                if mode == "basins":
                    verdict, detail, extra_diag = classify_basins_verdict(
                        drec, jrec, timed_out=dto, crashed=dcr, patch_failed=(patch is None), judge_failed=jfail
                    )
                else:
                    verdict, detail, extra_diag = classify_slope_verdict(
                        drec,
                        jrec,
                        tolerance=slope_tol,
                        timed_out=dto,
                        crashed=dcr,
                        patch_failed=(patch is None),
                        judge_failed=jfail,
                        daylight_rec=daylight_rec,
                    )

                # Store compact summary row (omit huge closed_nodes array and all geometry/paths)
                row = {
                    "idx": idx,
                    "split": c["split"],
                    "kind": c["kind"],
                    "tile_id": c["tile_name"].replace(".tif", "") if c.get("tile_name") else c["kind"],
                    "quantize_step": c.get("quantize_step", 0.0),
                    "local_frame": c.get("local_frame", True),
                    "mode": mode,
                    "verdict": verdict,
                    "detail": detail,
                    "z_min": round(z_min, 4) if z_min is not None else None,
                    "z_max": round(z_max, 4) if z_max is not None else None,
                    "relief_m": round(z_max - z_min, 4) if (z_min is not None and z_max is not None) else None,
                    "elapsed_ms": round(drec["elapsed_ms"], 3) if isinstance(drec, dict) and _is_finite_number(drec.get("elapsed_ms")) else round(d_wall_ms, 3),
                    "driver_wall_ms": round(d_wall_ms, 3),
                    "judge_wall_ms": round(j_wall_ms, 3),
                    "status": drec.get("status") if isinstance(drec, dict) else None,
                    "error": err_msg if err_msg else None,
                }
                if mode == "basins":
                    if isinstance(drec, dict):
                        for k in ("leaf_count", "closed_node_count", "closed_leaf_count", "total_closed_leaf_capacity"):
                            row[f"drv_{k}"] = drec.get(k)
                    if isinstance(jrec, dict):
                        for k in ("ref_leaf_count", "ref_closed_node_count", "ref_closed_leaf_count", "ref_total_closed_leaf_capacity", "n_flats_gt1", "max_flat_size"):
                            row[k] = jrec.get(k)
                else:
                    if isinstance(drec, dict):
                        for k in (
                            "is_complete", "local_frame_fallback", "coordinate_ratio", "used_toe_lowering",
                            "max_slope_ratio", "cut_volume", "fill_volume", "volume", "piece_vol_sum", "attempts",
                        ):
                            row[f"drv_{k}"] = drec.get(k)
                    if isinstance(jrec, dict):
                        for k in (
                            "reg_n_tris", "comp_n_tris", "inverted_slope_tris", "steep_slope_tris",
                            "max_slope_ratio_vs_spec", "reg_comp_missing", "max_reg_comp_z_err",
                            "reg_border_edges", "reg_border_non_toe_edges",
                            "catch_missing_reg_border", "max_catch_to_reg_border_err",
                            "reg_border_missing_catch", "max_reg_border_to_catch_err",
                            "active_toe_samples", "toe_missing_on_region",
                            "max_toe_region_err", "n_catch_pts", "max_catch_terrain_err",
                            "inverted_comp_tris", "xy_overlap_pairs", "area2d_rel_err",
                            "ref_cut_vol", "ref_fill_vol",
                            "oracle_reaches_boundary", "oracle_active_cells",
                            "oracle_cut_vol", "oracle_fill_vol",
                            "oracle_max_z_err", "oracle_p99_z_err", "oracle_mean_z_err",
                            "oracle_l1_vol_diff", "oracle_wrong_side_vol", "oracle_undecided_vol",
                        ):
                            row[k] = jrec.get(k)
                row.update(extra_diag)
                row.update(prov)
                out_f.write(json.dumps(row, separators=(",", ":")) + "\n")
                out_f.flush()
                completed += 1

            if os.path.exists(tin_path):
                os.remove(tin_path)

            if (completed % (len(modes) * 10) == 0) or (idx == cases[-1]["idx"]):
                dt = time.perf_counter() - t_start
                print(f"[{args.split}] completed {completed}/{len(cases)*len(modes)} runs in {dt:.1f}s (last idx={idx}, tile={c.get('tile_name') or c['kind']})")

    print(f"Done: {completed} rows written to {out_path} in {time.perf_counter() - t_start:.1f}s")
    return 0


def wilson_ci(k, n, z=1.959963984540054):
    if n <= 0:
        return 0.0, 0.0
    p = k / n
    denom = 1.0 + (z * z) / n
    center = (p + (z * z) / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + (z * z) / (4.0 * n)) / n)) / denom
    return max(0.0, center - half), min(1.0, center + half)


def _median(vals):
    if not vals:
        return float("nan")
    s = sorted(vals)
    m = len(s)
    return s[m // 2] if m % 2 == 1 else 0.5 * (s[m // 2 - 1] + s[m // 2])


def cmd_report(args):
    with open(args.rows, "r", encoding="utf-8") as f:
        rows = [json.loads(l) for l in f if l.strip()]
    if not rows:
        print("No rows found.")
        return 1
    commits = sorted({r.get("library_commit", "?") for r in rows})
    hashes = sorted({r.get("harness_sha256", "?")[:12] for r in rows})
    print(f"Rows: {len(rows)} | library_commit={commits} | harness_sha256={hashes}")

    by_mode = {}
    for r in rows:
        by_mode.setdefault(r["mode"], []).append(r)

    verdicts_order = [
        "right", "refused", "wrong_basins", "wrong_slope_angle",
        "wrong_toe_or_catch", "wrong_volume", "wrong_shape",
        "timeout", "crash", "not_judged",
    ]
    print("\n| Mode | Right | 95% Wilson CI | Ref | W.Basin | W.Angle | W.Catch | W.Vol | W.Shape | TO | Crash | NJ | Med ms | Max ms |")
    print("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for mode in ALL_MODES:
        mrows = by_mode.get(mode, [])
        if not mrows:
            continue
        n = len(mrows)
        vc = {v: sum(1 for r in mrows if r["verdict"] == v) for v in verdicts_order}
        rc = vc["right"]
        lo, hi = wilson_ci(rc, n)
        times = [r["elapsed_ms"] for r in mrows if _is_finite_number(r.get("elapsed_ms"))]
        print(
            f"| `{mode}` | {rc}/{n} ({100.0*rc/n:.1f}%) | [{100*lo:.1f}%, {100*hi:.1f}%] | "
            f"{vc['refused']} | {vc['wrong_basins']} | {vc['wrong_slope_angle']} | {vc['wrong_toe_or_catch']} | "
            f"{vc['wrong_volume']} | {vc['wrong_shape']} | {vc['timeout']} | {vc['crash']} | {vc['not_judged']} | "
            f"{_median(times):.1f} | {max(times) if times else 0:.1f} |"
        )

    nd_rows = [r for r in rows if r.get("status") == "NoDaylight"]
    if nd_rows:
        n_gen = sum(1 for r in nd_rows if r.get("nodaylight_genuine") is True)
        n_false = sum(1 for r in nd_rows if r.get("nodaylight_genuine") is False)
        n_unchk = len(nd_rows) - n_gen - n_false
        print(f"\nNoDaylight independent verification: {n_gen}/{len(nd_rows)} genuine (reaches_boundary=True), {n_false} non-genuine, {n_unchk} unchecked")
        for r in nd_rows:
            print(
                f"  NoDaylight: idx={r['idx']} tile={r['tile_id']} mode={r['mode']} relief={r.get('relief_m')} "
                f"reaches_boundary={r.get('oracle_reaches_boundary')} oracle_cut={r.get('oracle_cut_vol')} oracle_fill={r.get('oracle_fill_vol')}"
            )

    # more undecided than the judge's volume limit: "right" then says nothing about these hollows
    undecided = [r for r in rows if r["verdict"] == "right" and _is_finite_number(r.get("oracle_undecided_vol")) and r["oracle_undecided_vol"]
                 > max(SLOPE_ORACLE_L1_ABS_TOL, SLOPE_ORACLE_L1_REL_TOL * (r["oracle_cut_vol"] + r["oracle_fill_vol"]))]
    print(f"\nRight with more undecided volume than the volume limit: {len(undecided)}/{len(rows)}")
    for r in undecided:
        print(f"  undecided: idx={r['idx']} tile={r['tile_id']} kind={r['kind']} mode={r['mode']} {r['oracle_undecided_vol']:.3f} of {r['oracle_cut_vol'] + r['oracle_fill_vol']:.3f} m^3")

    slow_20 = [r for r in rows if _is_finite_number(r.get("elapsed_ms")) and r["elapsed_ms"] > 20000.0]
    print(f"\nRuns > 20 s: {len(slow_20)}/{len(rows)}")
    for r in sorted(rows, key=lambda x: x.get("elapsed_ms") or 0.0, reverse=True)[:8]:
        print(
            f"  slow: idx={r['idx']} kind={r['kind']} mode={r['mode']} {r['elapsed_ms']:.1f} ms "
            f"verdict={r['verdict']} ({r['detail']}) relief={r.get('relief_m')}"
        )

    non_right = [r for r in rows if r["verdict"] != "right"]
    print(f"\nNon-right rows ({len(non_right)}/{len(rows)}):")
    for r in non_right[:50]:
        print(
            f"  idx={r['idx']} tile={r['tile_id']} kind={r['kind']} mode={r['mode']} "
            f"verdict={r['verdict']} detail={r['detail']} status={r.get('status')} relief={r.get('relief_m')} ({r.get('elapsed_ms')} ms)"
        )
    return 0


def build_parser():
    p = argparse.ArgumentParser(
        description="Independent real-data benchmark harness for gs.TerrainBasins and gs.TerrainSlopeDesign "
        "(Group C of #3423, G2). Reports rates with 95%% Wilson intervals, shape/volume fidelity, and runtimes."
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    p_plan = sub.add_parser("plan", help="Plan deterministic pilot (10), unseen main (100), and stress (20) terrain cases.")
    p_plan.add_argument("--data-dir", required=True)
    p_plan.add_argument("--seed", type=int, default=SEED_TERRAIN)
    p_plan.add_argument("--allow-live-catalog", action="store_true", help="Allow a different catalog count/hash than the pinned 35,860-tile draw.")

    p_fetch = sub.add_parser("fetch", help="Download planned NRW DGM1 GeoTIFF tiles into <data-dir>/tiles and verify SHA-256 hashes.")
    p_fetch.add_argument("--data-dir", required=True)
    p_fetch.add_argument("--splits", default="pilot,main,stress")

    sub.add_parser("selfcheck", help="Run C++ selftest, basins + 3/3 slope + daylight canaries, and 24 planted judge checks.")

    p_run = sub.add_parser("run", help="Run terrain basins & slopes benchmark on a planned split.")
    p_run.add_argument("--data-dir", required=True)
    p_run.add_argument("--split", choices=["pilot", "main", "stress"], required=True)
    p_run.add_argument("--out", required=True)
    p_run.add_argument("--modes", default=",".join(ALL_MODES))
    p_run.add_argument("--driver-timeout", type=float, default=DEFAULT_DRIVER_TIMEOUT_S)
    p_run.add_argument("--judge-timeout", type=float, default=DEFAULT_JUDGE_TIMEOUT_S)
    p_run.add_argument("--resume", action="store_true")
    p_run.add_argument("--skip-canary", action="store_true")
    p_run.add_argument("--limit", type=int, default=0)

    p_rep = sub.add_parser("report", help="Summarize JSONL results with 95%% Wilson intervals and failure breakdown.")
    p_rep.add_argument("--rows", required=True)
    return p


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.cmd == "plan":
        out, n_cat, n_cases = plan_cases(args.data_dir, args.seed, allow_live_catalog=args.allow_live_catalog)
        print(f"Planned {n_cases} cases -> {out} (catalog={n_cat}, seed={args.seed})")
        return 0
    if args.cmd == "fetch":
        return cmd_fetch(args)
    if args.cmd == "selfcheck":
        res = run_selfcheck()
        print(json.dumps(res, indent=2))
        return 0
    if args.cmd == "run":
        return cmd_run(args)
    if args.cmd == "report":
        return cmd_report(args)
    return 2


if __name__ == "__main__":
    sys.exit(main())
