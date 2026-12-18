"""The shared checker of the black-box comparison (#2623): the same code and sample count for every tool, ours included; no certificate of any tool is used.
Per output mesh: finite, closed (every directed edge once and its reverse once, so oriented and manifold along edges), degenerate triangles, intersecting
triangle pairs by the library's exact test (MeshRepairMetrics.SelfIntersections, ExactTriangleIntersection, run by the dotnet driver `MeshOffsetThingi --selfint`:
pairs that share a vertex or an edge count where they intersect beyond it, degenerate triangles are skipped), and two deviation measures:
  dev_*  output -> input distance field: the signed distance of the input at a seeded sample of the output surface minus the requested signed d, over |d|
         (libigl signed distance, exact point to triangle distance, sign by pseudonormals; it favours tools that contour the distance field);
  cov_*  offset -> output: explicit points of the offset surface, p + d n at seeded samples p of the input with the face normal n, kept where the input's own signed
         distance there is d (the nearest point is p, so the point is on the true offset surface), and their exact distance to the output over |d| (a lost part or a
         hole shows here, a distance-field method gets no help); the two together are a two-sided Hausdorff estimate (hd2 = the larger one). The points stem from
         the flat faces only: the round patches at edges and vertices are not sampled."""
import json, os, sys, tempfile
import numpy as np
import ob_tools

SAMPLES = 20000
SEED = 20261218

def edges_closed(F):
    d = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]).astype(np.int64)
    n = int(F.max()) + 1 if len(F) else 1
    key = d[:, 0] * n + d[:, 1]
    rev = d[:, 1] * n + d[:, 0]
    if len(np.unique(key)) != len(key):
        return False, "edge used twice in one direction"
    ks = np.sort(key)
    pos = np.searchsorted(ks, rev)
    ok = (pos < len(ks)) & (ks[np.minimum(pos, len(ks) - 1)] == rev)
    return bool(ok.all()), ("" if ok.all() else "open edge")

def self_intersections(V, F, timeout=900):
    """-> (pairs, capped, note): the exact count of intersecting triangle pairs of the library (counted up to 100000); pairs None = not checked (note says why)"""
    if len(F) < 2:
        return 0, False, ""
    with tempfile.TemporaryDirectory() as wd:
        path = os.path.join(wd, "m.g3m1")
        ob_tools.oc.write_g3m1(path, V, F)
        rc, out, err, s, rss = ob_tools.run_child(["dotnet", ob_tools.DRIVER, "--selfint", path], timeout, ob_tools.CASE_ENV)
    if rc == "timeout":
        return None, False, "timeout"
    try:
        r = json.loads([l for l in out.splitlines() if l.startswith("{")][-1])
    except Exception:
        return None, False, "driver failed: " + (err or "")[-100:]
    if r["tris"] != r["tris_in_file"]:
        return None, False, "the library refused %d triangles (non-manifold edge)" % (r["tris_in_file"] - r["tris"])
    return int(r["selfint_pairs"]), bool(r["capped"]), ""

def samples(V, F, k=SAMPLES, seed=SEED, with_index=False):
    rng = np.random.default_rng(seed)
    T = V[F]
    area = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    if area.sum() <= 0:
        return (np.zeros((0, 3)), np.zeros(0, dtype=np.int64)) if with_index else np.zeros((0, 3))
    idx = rng.choice(len(F), size=k, p=area / area.sum())
    u = rng.random((k, 2)); f = u.sum(axis=1) > 1; u[f] = 1 - u[f]
    P = T[idx, 0] + u[:, :1] * (T[idx, 1] - T[idx, 0]) + u[:, 1:] * (T[idx, 2] - T[idx, 0])
    return (P, idx) if with_index else P

def signed_distance(P, V0, F0):
    import igl
    try:
        r = igl.signed_distance(P, V0, F0)
    except TypeError:
        r = igl.signed_distance(P, V0, F0, igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)
    return np.asarray(r[0], dtype=float)

def point_distance(P, V, F):
    import igl
    return np.sqrt(np.maximum(np.asarray(igl.point_mesh_squared_distance(P, V, F)[0], dtype=float), 0.0))

def coverage(V, F, V0, F0, signed_d, k=SAMPLES, seed=SEED + 1):
    """distances (over |d|) from explicit points of the offset surface to the output; the points: p + d n for samples p of the input (face normal n, input outward oriented), kept where the input's signed distance is d there"""
    P, idx = samples(V0, F0, k, seed, with_index=True)
    T = V0[F0]
    N = np.cross(T[idx, 1] - T[idx, 0], T[idx, 2] - T[idx, 0]); N /= np.maximum(np.linalg.norm(N, axis=1), 1e-300)[:, None]
    Y = P + signed_d * N
    keep = np.abs(signed_distance(Y, V0, F0) - signed_d) <= 1e-6 * abs(signed_d)
    Y = Y[keep]
    return (point_distance(Y, V, F) / abs(signed_d)) if len(Y) else np.zeros(0), int(keep.sum())

def check(V, F, V0, F0, signed_d, tol=0.125):
    """-> dict of the row fields of one output mesh (ints, floats, bools); V0, F0 the input (outward oriented), signed_d the signed offset distance"""
    r = {"tris": int(len(F))}
    if len(F) == 0:
        return dict(r, empty=True)
    r["finite"] = bool(np.isfinite(V).all())
    if not r["finite"]:
        return r
    r["closed"], why = edges_closed(F)
    if why:
        r["open_why"] = why
    T = V[F]
    area = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    r["degenerate_tris"] = int((area <= 1e-14 * max(float(area.max()), 1e-300)).sum())
    pairs, capped, note = self_intersections(V, F)          # pairs None: not checked
    r["selfint_pairs"] = pairs
    if capped: r["selfint_capped"] = True
    if note: r["selfint_note"] = note
    P = samples(V, F)
    dd = abs(signed_d)
    dev = np.abs(signed_distance(P, V0, F0) - signed_d) / dd
    r["dev_max_over_d"] = float(dev.max()); r["dev_p99_over_d"] = float(np.quantile(dev, 0.99))
    r["share_above_tol"] = float((dev > tol).mean())
    cov, nkeep = coverage(V, F, V0, F0, signed_d)
    r["cov_points"] = nkeep
    if len(cov) >= 100:
        r["cov_max_over_d"] = float(cov.max()); r["cov_p99_over_d"] = float(np.quantile(cov, 0.99)); r["cov_share_above_tol"] = float((cov > tol).mean())
        r["hd2_over_d"] = max(r["dev_max_over_d"], r["cov_max_over_d"])
    clean = r["closed"] and r["finite"] and r["selfint_pairs"] == 0
    r["clean"] = bool(clean)
    r["within"] = bool(r["dev_max_over_d"] <= tol)
    r["ok"] = bool(clean and r["within"])
    r["ok2"] = bool(r["ok"] and r.get("hd2_over_d", 1e9) <= tol)          # two-sided: also every explicit offset point within tol of the output
    return r
