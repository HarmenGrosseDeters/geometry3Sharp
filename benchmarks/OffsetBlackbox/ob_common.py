"""Mesh input/output of the black-box comparison (#2623): STL reader (binary or ascii, vertices welded by exact equality, outward orientation), the G3M1 file
of the dotnet driver (4 bytes "G3M1", int64 nv, int64 nt, float64 xyz per vertex, int32 abc per triangle) and the same file written from python."""
import struct
import numpy as np

def weld(tri):
    """tri: (n,3,3) float array of triangle corners -> V (m,3), F (n,3), welded by exact coordinate equality"""
    pts = tri.reshape(-1, 3)
    V, inv = np.unique(pts, axis=0, return_inverse=True)
    return V, inv.reshape(-1, 3).astype(np.int64)

def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if len(data) >= 84 and 84 + 50 * n == len(data):                 # binary
        rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
        return weld(rec["v"].astype(np.float64))
    toks = data.decode("ascii", errors="replace").split()           # ascii: "vertex x y z" groups
    pts = [float(toks[i + k]) for i, t in enumerate(toks) if t == "vertex" for k in (1, 2, 3)]
    return weld(np.array(pts, dtype=np.float64).reshape(-1, 3, 3))

def read_obj(path):
    V, F = [], []
    with open(path) as f:
        for l in f:
            if l.startswith("v "):
                V.append([float(x) for x in l.split()[1:4]])
            elif l.startswith("f "):
                ix = [int(t.split("/")[0]) - 1 for t in l.split()[1:]]
                F += [[ix[0], ix[i], ix[i + 1]] for i in range(1, len(ix) - 1)]
    return np.array(V, dtype=np.float64), np.array(F, dtype=np.int64)

def read_mesh(path):
    return read_obj(path) if path.lower().endswith(".obj") else read_stl(path)

def signed_volume(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)

def outward(V, F):
    """the triangles oriented so that the signed volume is positive (the clean list is closed and manifold, the orientation of a file is not promised)"""
    return (V, F[:, ::-1].copy()) if signed_volume(V, F) < 0 else (V, F)

def read_g3m1(path):
    with open(path, "rb") as f:
        if f.read(4) != b"G3M1":
            raise ValueError("not a G3M1 file")
        nv, nt = struct.unpack("<qq", f.read(16))
        V = np.fromfile(f, dtype="<f8", count=3 * nv).reshape(-1, 3)
        F = np.fromfile(f, dtype="<i4", count=3 * nt).reshape(-1, 3).astype(np.int64)
    return V, F

def write_g3m1(path, V, F):
    with open(path, "wb") as f:
        f.write(b"G3M1"); f.write(struct.pack("<qq", len(V), len(F)))
        np.ascontiguousarray(V, dtype="<f8").tofile(f); np.ascontiguousarray(F, dtype="<i4").tofile(f)

def write_stl(path, V, F):
    tri = V[F].astype("<f4")
    rec = np.zeros(len(F), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["v"] = tri
    with open(path, "wb") as f:
        f.write(b"\0" * 80); f.write(struct.pack("<I", len(F))); rec.tofile(f)

def cube(a=1.0):
    V = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], dtype=float) * a
    F = np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]], dtype=np.int64)
    return outward(V, F)

def sphere(r=0.5, n=24, center=(0.5, 0.5, 0.5)):
    """latitude/longitude sphere with n rings (fine enough that the tessellation error is far below the voxel sizes used)"""
    th = np.linspace(0, np.pi, n + 1)[1:-1]; ph = np.linspace(0, 2 * np.pi, 2 * n, endpoint=False)
    V = [[0, 0, 1]] + [[np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)] for t in th for p in ph] + [[0, 0, -1]]
    V = np.array(V) * r + np.array(center)
    m = len(ph); F = [[0, 1 + (j + 1) % m, 1 + j] for j in range(m)]
    for i in range(len(th) - 1):
        for j in range(m):
            a, b, c, d = 1 + i * m + j, 1 + i * m + (j + 1) % m, 1 + (i + 1) * m + j, 1 + (i + 1) * m + (j + 1) % m
            F += [[a, b, d], [a, d, c]]
    last = len(V) - 1
    F += [[last, 1 + (len(th) - 1) * m + j, 1 + (len(th) - 1) * m + (j + 1) % m] for j in range(m)]
    return outward(V, np.array(F, dtype=np.int64))


def copyleft_modules():
    """loaded modules of the libigl wheel that are GPL parts (copyleft, cgal, tetgen, triangle): the wheel ships them beside the MPL core, we must never import them (GPL code is not to be used even as a library); the list must stay empty"""
    import sys
    return sorted(m for m in sys.modules if m.startswith("igl.") and any(w in m.lower() for w in ("copyleft", "cgal", "tetgen", "triangle")))
