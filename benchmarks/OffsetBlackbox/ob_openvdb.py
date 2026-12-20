"""OpenVDB offset as a black box (#2623), run by the system Python of the apt package python3-openvdb (module pyopenvdb or openvdb):
mesh to level set at voxel size h (half width wide enough for the distance), iso-surface at the signed distance, volume to mesh.
usage: ob_openvdb.py <in.g3m1> <out.g3m1> <signed_d> <h>      exit 0: output written (maybe empty), 3: no surface / error (message on stderr)"""
import importlib, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ob_common as oc

def load():
    for name in ("openvdb", "pyopenvdb"):
        try:
            return importlib.import_module(name)
        except Exception:
            pass
    raise RuntimeError("no openvdb module")

def main():
    vdb = load()
    V, F = oc.read_g3m1(sys.argv[1]); d = float(sys.argv[3]); h = float(sys.argv[4])
    vox = abs(d) / h
    hw = max(3.0, vox + 3.0)
    g = vdb.FloatGrid.createLevelSetFromPolygons(V.astype(np.float32), triangles=F.astype(np.int32), transform=vdb.createLinearTransform(h), halfWidth=hw)
    pts, tris, quads = g.convertToPolygons(isovalue=d, adaptivity=0.0)
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3); tris = np.asarray(tris, dtype=np.int64).reshape(-1, 3); quads = np.asarray(quads, dtype=np.int64).reshape(-1, 4)
    # the points may come in index space; the input box tells (a world coordinate is within the input box grown by the distance and a few voxels)
    if len(pts):
        lo, hi = V.min(axis=0) - abs(d) - 4 * h, V.max(axis=0) + abs(d) + 4 * h
        if not ((pts >= lo).all() and (pts <= hi).all()):
            pts = pts * h
    T = np.vstack([tris, quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]]) if len(quads) else tris
    oc.write_g3m1(sys.argv[2], pts, T)
    print("openvdb %s points %d triangles %d quads %d half_width %.1f" % (getattr(vdb, "__version__", "?"), len(pts), len(tris), len(quads), hw), file=sys.stderr)

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("%s: %s" % (type(e).__name__, str(e)[:200]), file=sys.stderr)
        sys.exit(3)
