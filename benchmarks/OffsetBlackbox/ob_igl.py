"""libigl as a black box (#2623): signed distance of the input on a dense grid of spacing h, then libigl marching cubes at the level signed_d.
usage: ob_igl.py <in.g3m1> <out.g3m1> <signed_d> <h> <max_nodes>      exit 0: output written (maybe empty), 4: grid over max_nodes, 3: error"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ob_common as oc

def sd(P, V0, F0):
    import igl
    try:
        r = igl.signed_distance(P, V0, F0)
    except TypeError:
        r = igl.signed_distance(P, V0, F0, igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)
    return np.asarray(r[0], dtype=float)

def main():
    import igl
    V0, F0 = oc.read_g3m1(sys.argv[1]); signed_d = float(sys.argv[3]); h = float(sys.argv[4]); max_nodes = int(sys.argv[5])
    pad = abs(signed_d) + 2.3719 * h          # (not a multiple of h: the grid must not put nodes exactly on the faces of an axis aligned input, where marching cubes degenerates)
    lo = V0.min(axis=0) - pad; hi = V0.max(axis=0) + pad
    n = np.maximum(np.ceil((hi - lo) / h).astype(np.int64) + 1, 2)
    nodes = int(n[0]) * int(n[1]) * int(n[2])
    if nodes > max_nodes:
        print("grid over the node limit: %d nodes" % nodes, file=sys.stderr)
        sys.exit(4)
    xs, ys, zs = (lo[0] + h * np.arange(n[0]), lo[1] + h * np.arange(n[1]), lo[2] + h * np.arange(n[2]))
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    # index = x + nx * (y + ny * z): the x index runs fastest, so the arrays are flattened in the order (z, y, x)
    GV = np.stack([X.transpose(2, 1, 0).ravel(), Y.transpose(2, 1, 0).ravel(), Z.transpose(2, 1, 0).ravel()], axis=1)
    del X, Y, Z
    S = np.empty(len(GV))
    for s in range(0, len(GV), 1_000_000):
        S[s:s + 1_000_000] = sd(GV[s:s + 1_000_000], V0, F0)
    Vo, Fo, _ = igl.marching_cubes(S, GV, int(n[0]), int(n[1]), int(n[2]), float(signed_d))
    if len(Fo):
        Vo, Fo = oc.outward(np.asarray(Vo), np.asarray(Fo, dtype=np.int64))
    oc.write_g3m1(sys.argv[2], np.asarray(Vo).reshape(-1, 3), np.asarray(Fo, dtype=np.int64).reshape(-1, 3))
    if oc.copyleft_modules():
        raise RuntimeError("GPL parts of the libigl wheel were loaded: %s" % oc.copyleft_modules())
    print("libigl %s nodes %d" % (getattr(igl, "__version__", "?"), nodes), file=sys.stderr)

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("%s: %s" % (type(e).__name__, str(e)[:200]), file=sys.stderr)
        sys.exit(3)
