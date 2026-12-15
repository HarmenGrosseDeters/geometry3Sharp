#!/usr/bin/env python3
"""Independent check of the census angle and dihedral columns (P4(c) step 0, pre-registration #2736).
Usage: crosscheck.py <mesh.stl> <census row csv line file>
Own STL parser, own welding (identical float32 coordinates), own formulas (the dihedral from the two in-plane directions
perpendicular to the edge, the convex or reflex side from the normal), numpy. Prints one line `id,key=value,...` of the independent values
and `MISMATCH ...` lines against the census row. Exit code 1 when a MISMATCH is printed, else 0 (the workflow also counts MISMATCH lines)."""
import sys, struct, math
import numpy as np

def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else -1
    if len(data) == 84 + 50 * n and n > 0:
        a = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<3f4", (3,)), ("a", "<u2")]), count=n, offset=84)
        return a["v"].astype(np.float64).reshape(-1, 3)
    pts = []
    for line in data.decode("latin-1").splitlines():
        t = line.split()
        if len(t) == 4 and t[0] == "vertex":
            pts.append([float(x) for x in t[1:]])   # the library parses ASCII STL as double, so do not round to float32
    return np.array(pts, dtype=np.float64)

def main():
    mesh, rowfile = sys.argv[1], sys.argv[2]
    soup = read_stl(mesh)
    # identical-vertex weld on the float64 bit patterns (binary STL values are float32 widened to double, ASCII ones are double)
    uniq, inv = np.unique(np.ascontiguousarray(soup).view(np.uint64), axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    P = uniq.view(np.float64)
    T = inv.reshape(-1, 3)
    keep = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
    T = T[keep]
    # drop exact duplicate triangles (same vertex triple in the same or reverse order is a second triangle on the edge: DMesh3 keeps only the first)
    key = np.sort(T, axis=1)
    _, first = np.unique(key, axis=0, return_index=True)
    T = T[np.sort(first)]
    A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
    def ang(p, q, r):
        u, v = q - p, r - p
        return np.degrees(np.arctan2(np.linalg.norm(np.cross(u, v), axis=1), np.einsum("ij,ij->i", u, v)))
    ang3 = np.stack([ang(A, B, C), ang(B, C, A), ang(C, A, B)], axis=1)
    mn, mx = ang3.min(axis=1), ang3.max(axis=1)
    out = {"tris": len(T), "min_tri_angle": float(mn.min()), "cap_faces": int((mx >= 170).sum()), "needle_faces": int((mn < 5).sum())}
    # edges
    ed = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    tid = np.tile(np.arange(len(T)), 3)
    lo, hi = ed.min(axis=1), ed.max(axis=1)
    fwd = ed[:, 0] < ed[:, 1]
    order = np.lexsort((hi, lo))
    lo, hi, fwd, tid, ed = lo[order], hi[order], fwd[order], tid[order], ed[order]
    same = (lo[1:] == lo[:-1]) & (hi[1:] == hi[:-1])
    # run lengths
    start = np.r_[True, ~same]
    idx = np.flatnonzero(start)
    cnt = np.diff(np.r_[idx, len(lo)])
    closed = bool((cnt == 2).all())
    consistent = True
    dihs = []
    # volume sign relative to the first vertex
    o = P[T[0, 0]]
    vol = np.einsum("ij,ij->i", A - o, np.cross(B - o, C - o)).sum() / 6.0
    sign = 1.0 if vol >= 0 else -1.0
    two = idx[cnt == 2]
    for s in two:
        e1, e2 = s, s + 1
        if fwd[e1] == fwd[e2]:
            consistent = False
            continue
        a, b = P[lo[s]], P[hi[s]]
        t1, t2 = tid[e1], tid[e2]
        v1 = [x for x in T[t1] if x != lo[s] and x != hi[s]][0]
        v2 = [x for x in T[t2] if x != lo[s] and x != hi[s]][0]
        e = b - a
        L = np.linalg.norm(e)
        if L == 0: continue
        e = e / L
        u1 = P[v1] - a; u1 = u1 - e * np.dot(u1, e)
        u2 = P[v2] - a; u2 = u2 - e * np.dot(u2, e)
        n1, n2 = np.linalg.norm(u1), np.linalg.norm(u2)
        if n1 == 0 or n2 == 0: continue
        ang_in = math.degrees(math.atan2(np.linalg.norm(np.cross(u1, u2)), np.dot(u1, u2)))
        # outward normal of triangle 1 (orientation corrected by the volume sign); the edge is convex if the other triangle's opposite vertex lies behind it
        nn = np.cross(P[T[t1, 1]] - P[T[t1, 0]], P[T[t1, 2]] - P[T[t1, 0]]) * sign
        behind = np.dot(nn, P[v2] - a)
        if behind > 0: ang_in = 360.0 - ang_in      # reflex edge
        elif behind == 0 and np.dot(u1, u2) < 0: ang_in = 180.0
        dihs.append(ang_in)
    out["closed_oriented_manifold"] = int(closed and consistent)
    out["min_dihedral"] = float(min(dihs)) if dihs else float("nan")
    out["max_dihedral"] = float(max(dihs)) if dihs else float("nan")
    print("INDEPENDENT " + ",".join("%s=%s" % kv for kv in sorted(out.items())))
    # compare with the census row
    cols = open(rowfile).read().splitlines()
    hdr, row = cols[0].split(","), None
    import csv
    r = dict(zip(csv.reader([cols[0]]).__next__(), csv.reader([cols[1]]).__next__()))
    bad = []
    def cmp(name, mine, theirs, tol):
        try: t = float(theirs)
        except ValueError: bad.append("%s census value %r" % (name, theirs)); return
        if abs(mine - t) > tol * max(1.0, abs(t)) and not (math.isnan(mine) and math.isnan(t)):
            bad.append("%s independent %.9g census %.9g" % (name, mine, t))
    cmp("tris", out["tris"], r["tris"], 0)
    cmp("cap_faces", out["cap_faces"], r["cap_faces"], 0)
    cmp("needle_faces", out["needle_faces"], r["needle_faces"], 0)
    cmp("min_tri_angle", out["min_tri_angle"], r["min_tri_angle"], 1e-6)
    if out["closed_oriented_manifold"] and r["closed"] == "1" and r["inconsistent_edges"] == "0" and r["nonmanifold_edges"] == "0":
        cmp("min_dihedral", out["min_dihedral"], r["min_dihedral"], 1e-6)
        cmp("max_dihedral", out["max_dihedral"], r["max_dihedral"], 1e-6)
    elif out["closed_oriented_manifold"] != int(r["closed"] == "1" and r["inconsistent_edges"] == "0" and r["nonmanifold_edges"] == "0"):
        bad.append("closed/oriented/manifold flag differs (independent %d)" % out["closed_oriented_manifold"])
    print("MISMATCH " + "; ".join(bad) if bad else "MATCH")
    return 1 if bad else 0

sys.exit(main())
