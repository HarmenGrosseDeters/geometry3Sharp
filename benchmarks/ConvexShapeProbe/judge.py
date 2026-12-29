#!/usr/bin/env python3
# Shape check of a convex decomposition (#4466): judge.py <input.obj> <hulls.obj>  ->  one JSON line.
# gap: how far the input's surface is outside all hulls. excess: how far the hulls' outer surface is out of the input (0 inside the solid).
# Both over the diameter of the input's convex hull, the unit of the class's concavity threshold.
import json, sys
import numpy as np, igl, trimesh
from scipy.spatial import ConvexHull, distance

def load(path):
    V, parts, F = [], [], []
    for line in open(path):
        if line.startswith("v "): V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("o "): parts.append(len(F))
        elif line.startswith("f "): F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    V, F = np.array(V), np.array(F)
    cuts = (parts or [0]) + [len(F)]
    return V, [F[cuts[i]:cuts[i + 1]] for i in range(len(cuts) - 1) if cuts[i + 1] > cuts[i]]

def samples(V, F, k, rng):
    T = V[F]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    i = rng.choice(len(F), size=k, p=area / area.sum())
    u = rng.random((k, 2)); f = u.sum(1) > 1; u[f] = 1 - u[f]
    P = T[i, 0] + u[:, :1] * (T[i, 1] - T[i, 0]) + u[:, 1:] * (T[i, 2] - T[i, 0])
    return np.concatenate([P, V[np.unique(F)]])

def signed(P, V, F):
    return np.asarray(igl.signed_distance(P, V, F, igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)[0])

rng = np.random.default_rng(1)
V, (F,) = load(sys.argv[1])[0], [np.concatenate(load(sys.argv[1])[1])]
HV, H = load(sys.argv[2])
corner = V[ConvexHull(V, qhull_options="QJ").vertices]
D = float(distance.pdist(corner).max())
volume = float(np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6)
# the hulls as planes, turned outwards from their own centre
planes, open_or_bent, hull_volume = [], 0, 0.0
for h in H:
    P = HV[np.unique(h)]; c = P.mean(0)
    n = np.cross(HV[h[:, 1]] - HV[h[:, 0]], HV[h[:, 2]] - HV[h[:, 0]])
    size = np.linalg.norm(n, axis=1); keep = size > 1e-14 * D * D
    n, q = n[keep] / size[keep, None], HV[h[keep, 0]]
    flip = np.einsum("ij,ij->i", n, c - q) > 0; n[flip] = -n[flip]
    off = np.einsum("ij,ij->i", n, q)
    edges = np.sort(np.concatenate([h[:, [0, 1]], h[:, [1, 2]], h[:, [2, 0]]]), axis=1)
    closed = (np.unique(edges, axis=0, return_counts=True)[1] == 2).all()
    open_or_bent += int(not closed or (P @ n.T - off).max() > 1e-7 * D)
    planes.append((n, off, h))
    hull_volume += float(abs(np.einsum("ij,ij->i", HV[h[:, 0]] - c, np.cross(HV[h[:, 1]] - c, HV[h[:, 2]] - c)).sum()) / 6)

def outside(P):
    """distance of each point to the union of the hulls, 0 inside"""
    best = np.full(len(P), np.inf)
    for n, off, h in planes:
        todo = np.nonzero(best > 0)[0]
        if len(todo) == 0: break
        worst = np.max(np.concatenate([(P[s] @ n.T - off).max(1) for s in np.array_split(todo, max(1, len(todo) // 4000))])[:, None], axis=1)
        best[todo[worst <= 1e-7 * D]] = 0
        out = todo[worst > 1e-7 * D]
        if len(out):
            d = np.sqrt(np.maximum(igl.point_mesh_squared_distance(P[out], HV, h)[0], 0))
            best[out] = np.minimum(best[out], d)
    return best

gap = outside(samples(V, F, 20000, rng)) / D
# the outer surface of the union: points of each hull that are not inside another one
outer = []
for i, (n, off, h) in enumerate(planes):
    P = samples(HV, h, max(200, 20000 // len(planes)), rng)
    inner = np.zeros(len(P), bool)
    for j, (m, o, _) in enumerate(planes):
        if i != j: inner |= (P @ m.T - o).max(1) < -1e-6 * D
    outer.append(P[~inner])
P = np.concatenate(outer)
excess = np.maximum(signed(P, V, F), 0) / D
print(json.dumps({"gap_max": float(gap.max()), "gap_share": float((gap > 0.01).mean()), "excess_max": float(excess.max()), "excess_p99": float(np.quantile(excess, 0.99)),
                  "excess_share": float((excess > 0.05).mean()), "bad_hulls": open_or_bent, "hulls": len(H), "volume_ratio": hull_volume / volume if volume > 0 else None}))
