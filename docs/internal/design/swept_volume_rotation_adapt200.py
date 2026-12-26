#!/usr/bin/env python3
"""Reproduce and verify the pre-registered 200-cutter adaptive-N table for PR 2 (#3093 / #3128).

Usage (runner step 0 before the PR 2 real-data run; meshes stay outside the repository):
    python3 -I docs/internal/design/swept_volume_rotation_adapt200.py <mesh_dir> \
        [--csv benchmarks/BooleanComparison/thingi-pairs/clean_models.csv] \
        [--out adapt200_table.csv] \
        [--check-sha d3521bd37a2bcba403e71fb169c663081b136edf9c0ef7e322ae4e7c14d90de7]

Pinned definitions (see docs/internal/design/SWEPT_VOLUME_ROTATION.md §6.2 & §7, finding B4):
  - Sample draw: sort clean_models.csv rows by int(id), then
        random.Random(20261221).sample(rows, 200)
    and sort the drawn 200 rows by int(id).
  - diam: AABB diagonal length sqrt(dx^2 + dy^2 + dz^2) of all STL triangle vertices.
  - center: AABB midpoint (0.5 * (min + max)).
  - rz_d: max_v hypot(v.x - center.x, v.y - center.y) / diam (rotation around Z through center).
  - roff10_d: max_v hypot((v.x - center.x) - 10 * diam, v.y - center.y) / diam (Z axis shifted +10*diam in X).
  - pitch 1*diam: total axial travel d_par = 1.0 * diam over the full move (d_par / N per step).
  - Adaptive step rule: minimum uniform integer N in [1, 1024] with dt = total_rad / N < pi such that
        eps_tight(r_over_d, dt, d_par_over_d / N) <= 1e-3
    using the tight §4.4 bound:
        L = sqrt((2 * r_over_d * sin(dt / 2))^2 + (d_par_over_d / N)^2)
        eps_tight = (L * dt / 8) * min(pi / 2, 1 / (1 - dt^2 / 24)).
    (Runtime PR 2 code evaluates L_max^+ with rounding slack 2*BitIncrement(sqrt(3))*eta_k and
    upward rounding; at tol = 1e-3, eta_k ~ 1e-15*diam is ~12 orders of magnitude below tol.)
"""
import argparse
import csv
import hashlib
import math
import pathlib
import random
import statistics
import struct
import sys

SEED = 20261221
SAMPLE_COUNT = 200
DEFAULT_TOL = 1e-3
MAX_N = 1024
ANGLES_DEG = (5, 30, 90, 179)
DEFAULT_CSV = "benchmarks/BooleanComparison/thingi-pairs/clean_models.csv"
EXPECTED_IDS_SHA256 = "89f22b421c5b7be41cafe3745abc5e0caa52ac07c162c7c45c2d00648989505a"
EXPECTED_TABLE_SHA256 = "d3521bd37a2bcba403e71fb169c663081b136edf9c0ef7e322ae4e7c14d90de7"


def read_stl_verts(path):
    """Read triangle count and vertex coordinate lists from a binary or ASCII STL file."""
    data = path.read_bytes()
    if len(data) >= 84:
        ntri = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * ntri == len(data) and ntri > 0:
            xs = []
            ys = []
            zs = []
            buf = memoryview(data)
            off = 84
            for _ in range(ntri):
                ax, ay, az, bx, by, bz, cx, cy, cz = struct.unpack_from("<9f", buf, off + 12)
                xs.extend((ax, bx, cx))
                ys.extend((ay, by, cy))
                zs.extend((az, bz, cz))
                off += 50
            return ntri, xs, ys, zs
    xs = []
    ys = []
    zs = []
    ntri = 0
    for line in data.decode("utf-8", "replace").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            xs.append(float(parts[1]))
            ys.append(float(parts[2]))
            zs.append(float(parts[3]))
        elif s.startswith("endfacet"):
            ntri += 1
    return ntri, xs, ys, zs


def eps_tight_p(r_over_d, dt, d_par_step_over_d):
    """Tight §4.4 axis-free screw chord-deviation upper bound (normalized by tool AABB diagonal)."""
    chord_perp = 2.0 * r_over_d * math.sin(dt / 2.0)
    length = math.sqrt(chord_perp * chord_perp + d_par_step_over_d * d_par_step_over_d)
    denom = 1.0 - (dt * dt) / 24.0
    factor = min(math.pi / 2.0, 1.0 / denom) if denom > 0.0 else math.pi / 2.0
    return (length * dt / 8.0) * factor


def min_uniform_n(r_over_d, total_deg, d_par_total_over_d, tol=DEFAULT_TOL, max_n=MAX_N):
    """Smallest uniform integer N in [1, max_n] meeting tol with dt < pi."""
    total_rad = math.radians(total_deg)
    for n in range(1, max_n + 1):
        dt = total_rad / n
        if dt < math.pi and eps_tight_p(r_over_d, dt, d_par_total_over_d / n) <= tol:
            return n
    return max_n + 1


def build_table(mesh_dir, csv_path, tol=DEFAULT_TOL):
    with open(csv_path, encoding="utf-8") as f:
        rows = sorted(
            csv.DictReader(line for line in f if not line.startswith("#")),
            key=lambda r: int(r["id"]),
        )
    sample = sorted(random.Random(SEED).sample(rows, SAMPLE_COUNT), key=lambda r: int(r["id"]))
    ids_sha = hashlib.sha256(",".join(r["id"] for r in sample).encode("utf-8")).hexdigest()
    if ids_sha != EXPECTED_IDS_SHA256:
        raise ValueError(f"Sample ID SHA256 mismatch: {ids_sha} != {EXPECTED_IDS_SHA256}")

    header = (
        "id,tris,rz_d,roff10_d,"
        "ctr_5,ctr_30,ctr_90,ctr_179,"
        "ctr_p_5,ctr_p_30,ctr_p_90,ctr_p_179,"
        "off10_5,off10_30,off10_90,off10_179,"
        "off10_p_5,off10_p_30,off10_p_90,off10_p_179"
    )
    lines = [header]
    parsed = []
    for r in sample:
        mid = int(r["id"])
        csv_tris = int(r["tris"])
        stl_path = pathlib.Path(mesh_dir) / f"{mid}.stl"
        if not stl_path.is_file():
            raise FileNotFoundError(f"Missing STL outside repo: {stl_path}")
        ntri, xs, ys, zs = read_stl_verts(stl_path)
        if ntri != csv_tris:
            raise ValueError(f"Model {mid}: STL triangles {ntri} != clean_models.csv {csv_tris}")
        minx, maxx = min(xs), max(xs)
        miny, maxy = min(ys), max(ys)
        minz, maxz = min(zs), max(zs)
        cx = 0.5 * (minx + maxx)
        cy = 0.5 * (miny + maxy)
        dx = maxx - minx
        dy = maxy - miny
        dz = maxz - minz
        diam = math.sqrt(dx * dx + dy * dy + dz * dz)
        rz = max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)) / diam
        ro = max(math.hypot((x - cx) - 10.0 * diam, y - cy) for x, y in zip(xs, ys)) / diam
        ns = []
        for rad_d, d_par in ((rz, 0.0), (rz, 1.0), (ro, 0.0), (ro, 1.0)):
            for deg in ANGLES_DEG:
                ns.append(min_uniform_n(rad_d, deg, d_par, tol=tol))
        lines.append(",".join([str(mid), str(ntri), f"{rz:.6f}", f"{ro:.6f}"] + [str(n) for n in ns]))
        parsed.append((mid, ntri, ns))

    csv_text = "\n".join(lines)
    table_sha = hashlib.sha256(csv_text.encode("utf-8")).hexdigest()
    return csv_text, table_sha, ids_sha, parsed


def main(argv=None):
    ap = argparse.ArgumentParser(description="Regenerate and verify PR 2 200-cutter N_adapt table.")
    ap.add_argument("mesh_dir", help="Directory containing the 200 Thingi10K STLs (outside repo)")
    ap.add_argument("--csv", default=DEFAULT_CSV, help="Path to clean_models.csv")
    ap.add_argument("--out", default="", help="Optional output CSV path")
    ap.add_argument("--cap", type=int, default=250_000, help="MaxRawTriangles for refusal summary")
    ap.add_argument("--k-max", type=int, default=92, help="Worst-case tris/hull+cap factor (92/68/44)")
    ap.add_argument("--check-sha", default="", help="Exit non-zero if table SHA256 != expected value")
    args = ap.parse_args(argv)

    csv_text, table_sha, ids_sha, parsed = build_table(args.mesh_dir, args.csv)
    if args.out:
        pathlib.Path(args.out).write_text(csv_text + "\n", encoding="utf-8")

    tris_list = sorted(t for _, t, _ in parsed)
    print(f"ids={len(parsed)} median_tris={statistics.median(tris_list)} ids_sha256={ids_sha}")
    print(f"table_sha256={table_sha}")

    labels = [
        "ctr_5", "ctr_30", "ctr_90", "ctr_179",
        "ctr_p_5", "ctr_p_30", "ctr_p_90", "ctr_p_179",
        "off10_5", "off10_30", "off10_90", "off10_179",
        "off10_p_5", "off10_p_30", "off10_p_90", "off10_p_179",
    ]
    print(f"Refusal summary for |F| * (1 + N * {args.k_max}) > {args.cap:,}:")
    for idx, label in enumerate(labels):
        ns = [row[2][idx] for row in parsed]
        ref = sum(1 for (_, t, _), n in zip(parsed, ns) if t * (1 + n * args.k_max) > args.cap)
        print(f"  {label:11s}: N=[{min(ns):3d}..{max(ns):3d}] refused={ref:3d}/200 passing={200 - ref:3d}")

    if args.check_sha and table_sha != args.check_sha:
        print(f"ERROR: table SHA256 mismatch: {table_sha} != {args.check_sha}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
