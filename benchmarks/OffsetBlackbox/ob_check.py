"""The shared checker of the black-box comparison (#2623): the same code and sample count for every tool, ours included; no certificate of any tool is used.
Per output mesh: finite, closed (every directed edge once and its reverse once, so oriented and manifold along edges), degenerate triangles, pairs of
triangles that intersect (broad phase on a uniform grid, exact separating-axis test in float64; pairs that share a vertex are skipped, a documented limit),
and the deviation (signed distance of the input at the output samples - signed d) / |d| at a seeded sample of the output surface (libigl signed distance,
exact point to triangle distance, sign by pseudonormals; libigl is used as an installed package, black box)."""
import numpy as np

SAMPLES = 20000
SEED = 20261218
MAX_TRIS_SELFINT = 600000          # above this the intersection test is not run (reported as not checked)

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

def _pairs(lo, hi, cell):
    """candidate pairs of triangles whose boxes overlap a common grid cell (a triangle in more than 64 cells goes into the big list: tested against all)"""
    n = len(lo)
    c0 = np.floor(lo / cell).astype(np.int64); c1 = np.floor(hi / cell).astype(np.int64)
    span = c1 - c0 + 1
    cnt = span[:, 0] * span[:, 1] * span[:, 2]
    big = np.nonzero(cnt > 64)[0]
    small = np.nonzero(cnt <= 64)[0]
    ids, cells = [], []
    # expand the cells of the small triangles without a python loop per triangle: one pass per offset (dx, dy, dz) up to the largest span
    mx = span[small].max(axis=0) if len(small) else np.zeros(3, dtype=np.int64)
    mn = c0.min(axis=0) - 1
    ext = (c1.max(axis=0) - mn + 2)
    for dx in range(int(mx[0])):
        for dy in range(int(mx[1])):
            for dz in range(int(mx[2])):
                m = small[(span[small, 0] > dx) & (span[small, 1] > dy) & (span[small, 2] > dz)]
                if len(m) == 0:
                    continue
                cc = c0[m] - mn + np.array([dx, dy, dz])
                cells.append((cc[:, 0] * ext[1] + cc[:, 1]) * ext[2] + cc[:, 2]); ids.append(m)
    out = []
    if cells:
        cells = np.concatenate(cells); ids = np.concatenate(ids)
        o = np.argsort(cells, kind="stable"); cells = cells[o]; ids = ids[o]
        # the members of a cell are consecutive; every member pairs with the ones after it in its cell
        ends = np.searchsorted(cells, cells, side="right")
        k = ends - np.arange(len(cells)) - 1
        tot = int(k.sum())
        if tot:
            i = np.repeat(np.arange(len(cells)), k)
            off = np.arange(tot) - np.repeat(np.cumsum(k) - k, k)
            j = i + 1 + off
            a, b = ids[i], ids[j]
            out.append(np.stack([np.minimum(a, b), np.maximum(a, b)], axis=1))
    for t in big:
        ov = np.nonzero((lo <= hi[t]).all(axis=1) & (hi >= lo[t]).all(axis=1))[0]
        ov = ov[ov != t]
        out.append(np.stack([np.minimum(ov, t), np.maximum(ov, t)], axis=1))
    if not out:
        return np.zeros((0, 2), dtype=np.int64)
    p = np.concatenate(out)
    return np.unique(p, axis=0) if len(p) else p

def _separated(P, Q):
    """P, Q: (n,3,3) triangle corners; True where a separating axis (the 2 normals, the 9 edge cross products, the 6 in-plane edge normals) has a positive gap"""
    n = len(P)
    EP = np.stack([P[:, 1] - P[:, 0], P[:, 2] - P[:, 1], P[:, 0] - P[:, 2]], axis=1)
    EQ = np.stack([Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 1], Q[:, 0] - Q[:, 2]], axis=1)
    NP = np.cross(EP[:, 0], EP[:, 1]); NQ = np.cross(EQ[:, 0], EQ[:, 1])
    axes = [NP, NQ]
    for i in range(3):
        for j in range(3):
            axes.append(np.cross(EP[:, i], EQ[:, j]))
    for i in range(3):
        axes.append(np.cross(NP, EP[:, i])); axes.append(np.cross(NQ, EQ[:, i]))
    sep = np.zeros(n, dtype=bool)
    scale = np.maximum(np.abs(P).max(axis=(1, 2)), np.abs(Q).max(axis=(1, 2)))
    for A in axes:
        L = np.linalg.norm(A, axis=1)
        An = A / np.where(L > 0, L, 1)[:, None]
        p = np.einsum("nk,nck->nc", An, P); q = np.einsum("nk,nck->nc", An, Q)
        gap = np.maximum(q.min(axis=1) - p.max(axis=1), p.min(axis=1) - q.max(axis=1))
        sep |= (gap > 1e-12 * scale) & (L > 1e-14 * scale * scale)
    return sep

def self_intersections(V, F):
    """number of intersecting triangle pairs that share no vertex (None: not checked)"""
    if len(F) > MAX_TRIS_SELFINT or len(F) < 2:
        return None if len(F) > MAX_TRIS_SELFINT else 0
    T = V[F]
    lo = T.min(axis=1); hi = T.max(axis=1)
    ext = (hi - lo).max(axis=1)
    cell = max(float(np.median(ext)) * 2.0, 1e-12)
    pairs = _pairs(lo, hi, cell)
    if len(pairs) == 0:
        return 0
    a, b = pairs[:, 0], pairs[:, 1]
    keep = (lo[a] <= hi[b]).all(axis=1) & (hi[a] >= lo[b]).all(axis=1)
    FA, FB = F[a], F[b]
    shared = (FA[:, :, None] == FB[:, None, :]).any(axis=(1, 2))
    keep &= ~shared
    a, b = a[keep], b[keep]
    total = 0
    for s in range(0, len(a), 400000):
        sl = slice(s, s + 400000)
        total += int((~_separated(T[a[sl]], T[b[sl]])).sum())
    return total

def samples(V, F, k=SAMPLES, seed=SEED):
    rng = np.random.default_rng(seed)
    T = V[F]
    area = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    if area.sum() <= 0:
        return np.zeros((0, 3))
    idx = rng.choice(len(F), size=k, p=area / area.sum())
    u = rng.random((k, 2)); f = u.sum(axis=1) > 1; u[f] = 1 - u[f]
    return T[idx, 0] + u[:, :1] * (T[idx, 1] - T[idx, 0]) + u[:, 1:] * (T[idx, 2] - T[idx, 0])

def signed_distance(P, V0, F0):
    import igl
    try:
        r = igl.signed_distance(P, V0, F0)
    except TypeError:
        r = igl.signed_distance(P, V0, F0, igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)
    return np.asarray(r[0], dtype=float)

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
    r["selfint_pairs"] = self_intersections(V, F)          # None: not checked
    P = samples(V, F)
    dd = abs(signed_d)
    dev = np.abs(signed_distance(P, V0, F0) - signed_d) / dd
    r["dev_max_over_d"] = float(dev.max()); r["dev_p99_over_d"] = float(np.quantile(dev, 0.99))
    r["share_above_tol"] = float((dev > tol).mean())
    clean = r["closed"] and r["finite"] and r["selfint_pairs"] in (0, None)
    r["clean"] = bool(clean)
    r["within"] = bool(r["dev_max_over_d"] <= tol)
    r["ok"] = bool(clean and r["within"])
    return r
