#!/usr/bin/env python3
"""A second judge for the comparison with other tools (compare_tools.py) that does not use our library: Open3D (rays, distances) and Manifold.

  second_judge.py <input.obj> <result.obj|.stl> [scale x y z]     the result stands at scale * input + (x, y, z)

The limits are those registered on #3248. Only surface that is seen from outside counts, weighted by how well it is seen (rays from 64 directions).
"""
import json
import sys

import numpy as np

DIRECTIONS, GRID, SOLID_GRID = 64, 200, 48
WALL_MM, MAX_THIN, MAX_BAD_RAYS = 0.4, 0.05, 0.001
KEPT, KEPT_FINE, NEAR, TOLERANCE = 0.999, 0.99, 0.95, 0.01


def scene(v, f):
    import open3d as o3d
    s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    return s


def tensor(a):
    import open3d as o3d
    return o3d.core.Tensor(np.ascontiguousarray(a, np.float32))


def directions():
    i = np.arange(DIRECTIONS) + 0.5
    z, turn = 1 - 2 * i / DIRECTIONS, np.pi * (1 + 5 ** 0.5) * i
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(turn), r * np.sin(turn), z], 1)


def rays(v, grid):
    """Per direction a square grid of parallel rays that covers the part. The part is centred on the origin."""
    radius = float(np.linalg.norm(v, axis=1).max()) * 1.001
    at = ((np.arange(grid) + 0.5) / grid * 2 - 1) * radius
    x, y = (m.ravel()[:, None] for m in np.meshgrid(at, at))
    for d in directions():
        a = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.6 else [0, 1, 0])
        a /= np.linalg.norm(a)
        yield np.concatenate([x * a + y * np.cross(d, a) - 1.01 * radius * d, np.broadcast_to(d, (len(x), 3))], 1)


def seen(s, v, grid=GRID):
    """The points that are seen from outside, and the normals there."""
    points, normals = [], []
    for r in rays(v, grid):
        hit = s.cast_rays(tensor(r))
        t = hit["t_hit"].numpy()
        ok = np.isfinite(t)
        points.append(r[ok, :3] + t[ok, None] * r[ok, 3:])
        normals.append(hit["primitive_normals"].numpy()[ok])
    return np.concatenate(points), np.concatenate(normals)


def bad_rays(v, f):
    """The share of the rays that hit, along which the count of surfaces entered minus left is not always 0 or 1 or does not end at 0."""
    corner = v[f]
    normals = np.cross(corner[:, 1] - corner[:, 0], corner[:, 2] - corner[:, 0])
    # Open3D reports one hit where two triangles lie on each other: faces of parts that touch look opposite ways, so each way gets its own scene
    side = normals @ [0.36, 0.48, 0.8] > 0
    halves = [(np.nonzero(m)[0], scene(v, f[m])) for m in (side, ~side) if m.any()]
    bad = hits = 0
    for r in rays(v, SOLID_GRID):
        found = [(faces, s.list_intersections(tensor(r))) for faces, s in halves]
        ray, t = (np.concatenate([x[k].numpy() for _, x in found]) for k in ("ray_ids", "t_hit"))
        ray = ray.astype(np.int64)
        if not len(ray):
            continue
        normal = np.concatenate([normals[faces[x["primitive_ids"].numpy()]] for faces, x in found])
        enters = np.where(normal @ r[0, 3:] < 0, 1, -1)
        # at one depth (within the rounding of the rays) first out, then in: parts that only touch are no fault
        order = np.lexsort((t, ray))
        ray, t, enters = ray[order], t[order], enters[order]
        depth = np.cumsum(np.r_[True, (ray[1:] != ray[:-1]) | (np.diff(t) > np.abs(v).max() * 1e-5)])
        order = np.lexsort((enters, depth))
        ray, enters = ray[order], enters[order]
        total = np.cumsum(enters)
        first = np.r_[True, ray[1:] != ray[:-1]]
        before = (total - enters)[first][np.cumsum(first) - 1]
        count = total - before
        last = np.r_[first[1:], True]
        wrong = (count > 1) | (count < 0) | last & (count != 0)
        hits += int(first.sum())
        bad += len(np.unique(ray[wrong]))
    return bad / hits if hits else 1.0


def manifold_reason(v, f):
    """"" if Manifold takes the mesh as a closed, manifold solid; as the tool wrote it, or else with equal points merged (a file without shared points)."""
    import manifold3d
    merged, index = np.unique(v, axis=0, return_inverse=True)
    reason = ""
    for points, faces in ((v, f), (merged, index.reshape(-1)[f])):
        try:
            m = manifold3d.Manifold(manifold3d.Mesh64(points.astype(np.float64), faces.astype(np.uint64)))
        except Exception as e:      # newer releases refuse the mesh at once
            reason = type(e).__name__
            continue
        if m.status() == manifold3d.Error.NoError and not m.is_empty():
            return ""
        reason = str(m.status()).split(".")[-1]
    return reason


def distances(s, points):
    return s.compute_distance(tensor(points)).numpy()


def judge(v, f, rv, rf, mm):
    """v, f: the input, already at the place of the result. mm: mm per unit."""
    centre = (v.max(0) + v.min(0)) / 2
    v, rv = (v - centre) * mm, (rv - centre) * mm
    diagonal = float(np.linalg.norm(v.max(0) - v.min(0)))
    rough, fine = TOLERANCE * diagonal, min(TOLERANCE * diagonal, WALL_MM)
    given, made = scene(v, f), scene(rv, rf)
    points, _ = seen(given, v)
    far = distances(made, points)
    result_points, normals = seen(made, rv)
    near = float((distances(given, result_points) <= rough).mean()) if len(result_points) else 0.0
    # material behind: from just below the surface along the inward normal to the next surface
    start = result_points - 1e-4 * WALL_MM * normals
    behind = made.cast_rays(tensor(np.concatenate([start, -normals], 1)))["t_hit"].numpy()
    row = {"manifold": manifold_reason(rv, rf), "bad_rays": float(bad_rays(rv, rf)), "kept": float((far <= rough).mean()), "kept_fine": float((far <= fine).mean()),
           "near": near, "thin": float((behind < WALL_MM).mean()) if len(behind) else 1.0}
    row["reason"] = ("not_solid" if row["manifold"] or row["bad_rays"] > MAX_BAD_RAYS else "shape_lost" if row["kept"] < KEPT or row["kept_fine"] < KEPT_FINE
                     else "shape_added" if near < NEAR else "too_thin" if row["thin"] > MAX_THIN else "")
    return row


def main():
    from compare_tools import mm_per_unit, read_obj
    v, f = read_obj(sys.argv[1])
    if sys.argv[2].endswith(".stl"):
        rows = np.fromfile(sys.argv[2], dtype=[("n", "<f4", 3), ("t", "<f4", (3, 3)), ("a", "<u2")], offset=84)
        rv, rf = rows["t"].reshape(-1, 3).astype(float), np.arange(3 * len(rows)).reshape(-1, 3)
    else:
        rv, rf = read_obj(sys.argv[2])
    mm = mm_per_unit(v)
    if len(sys.argv) > 3:       # the part was brought to its size in mm
        scale, *move = map(float, sys.argv[3:7])
        v, mm = v * scale + np.array(move), 1.0
    print("ROW " + json.dumps(judge(v, f, rv, rf, mm)))


if __name__ == "__main__":
    main()
