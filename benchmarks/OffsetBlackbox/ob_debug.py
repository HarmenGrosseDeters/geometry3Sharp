"""TEMPORARY diagnostic (not committed to master): why do explicit offset points sit far from every tool's output? usage: ob_debug.py <data dir> <id> <Outward|Inward> <fraction>"""
import os, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ob_common as oc, ob_check as ck, ob_tools as tools
import igl
d, mid, mode, frac = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
import thingi_offset as base
path = base.mesh_path(d, mid)
V0, F0 = oc.outward(*oc.read_mesh(path))
diag = float(np.linalg.norm(V0.max(axis=0) - V0.min(axis=0))); dist = frac * diag; sd = dist if mode == "Outward" else -dist
print("input tris", len(F0), "volume", oc.signed_volume(V0, F0), "diag", diag)
T = V0[F0]; area = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
print("area min/median/max", area.min(), np.median(area), area.max(), "tiny (<1e-9 median)", int((area < 1e-9 * np.median(area)).sum()))
with tempfile.TemporaryDirectory() as wd:
    kind, info, mesh = tools.ours(path, mode, frac, os.path.join(wd, "o.g3m1"), 600, "refine")
    print("ours", kind, info)
    V, F = mesh
    P, idx = ck.samples(V0, F0, 20000, ck.SEED + 1, with_index=True)
    N = np.cross(T[idx, 1] - T[idx, 0], T[idx, 2] - T[idx, 0]); N /= np.maximum(np.linalg.norm(N, axis=1), 1e-300)[:, None]
    Y = P + sd * N
    S = ck.signed_distance(Y, V0, F0)
    keep = np.abs(S - sd) <= 1e-6 * abs(sd)
    Yk = Y[keep]; Pk = P[keep]; Ik = idx[keep]
    dist_out = ck.point_distance(Yk, V, F) / abs(sd)
    wn = np.asarray(igl.winding_number(V0, F0, Yk), dtype=float)
    unsigned = ck.point_distance(Yk, V0, F0) / abs(sd)
    wn_out = np.asarray(igl.winding_number(V, F, Yk), dtype=float)
    print("kept", int(keep.sum()), "of", len(P), "; far points (dist to output > 0.5 d):", int((dist_out > 0.5).sum()))
    for k in np.argsort(-dist_out)[:8]:
        print("far: dist_out/d %.3f  unsigned_in/d %.4f  winding_in %.3f  winding_out %.3f  tri_area/median %.3g" % (dist_out[k], unsigned[k], wn[k], wn_out[k], area[Ik[k]] / np.median(area)))
    near = dist_out <= 0.5
    print("near points: winding_in min/max", wn[near].min() if near.any() else None, wn[near].max() if near.any() else None)
    print("--- ray profiles of the 3 farthest points (t in units of d along the face normal)")
    for k in np.argsort(-dist_out)[:3]:
        i = np.nonzero(keep)[0][k]
        print("point", k, "tri", int(idx[i]), "normal", N[i], "ours-sign dot check")
        for t in (-1.0, -0.5, -0.1, 0.0, 0.1, 0.5, 1.0, 2.0):
            q = (P[i] + (sd + t * abs(sd)) * N[i])[None, :]
            print("  t %+.1f: unsigned_in/d %.3f  signed_in/d %.3f  wn_in %.3f  wn_out %.3f  dist_out/d %.3f" % (
                t, ck.point_distance(q, V0, F0)[0] / abs(sd), ck.signed_distance(q, V0, F0)[0] / abs(sd),
                igl.winding_number(V0, F0, q)[0], igl.winding_number(V, F, q)[0], ck.point_distance(q, V, F)[0] / abs(sd)))
    rng = np.random.default_rng(5)
    lo, hi = V0.min(axis=0) - abs(sd), V0.max(axis=0) + abs(sd)
    R = rng.uniform(lo, hi, (20000, 3))
    w = np.asarray(igl.winding_number(V0, F0, R)); wo = np.asarray(igl.winding_number(V, F, R))
    print("input winding at random points: share |w|<0.01 %.3f, share |w-1|<0.01 %.3f, other %.3f" % ((abs(w) < .01).mean(), (abs(w - 1) < .01).mean(), 1 - (abs(w) < .01).mean() - (abs(w - 1) < .01).mean()))
    u = np.asarray(ck.point_distance(R, V0, F0)) / abs(sd)
    print("random points with winding_in 0, unsigned_in > 1.05 d, but winding_out 1:", int(((abs(w) < .01) & (u > 1.05) & (abs(wo - 1) < .01)).sum()), "of", int(((abs(w) < .01) & (u > 1.05)).sum()))
    print("random points with winding_in 1 (inside) and winding_out 0:", int(((abs(w - 1) < .01) & (abs(wo) < .01)).sum()))
