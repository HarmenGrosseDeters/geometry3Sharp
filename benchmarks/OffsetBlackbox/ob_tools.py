"""The tools of the black-box comparison (#2623). All are installed packages or binaries used as black boxes (no source is read or copied):
ours (dotnet driver MeshOffsetThingi, default and with RefineUncertified + FallbackToFinerCell), OpenVDB (system Python script ob_openvdb.py) at the cell h and at
h/2, and libigl signed distance on a dense grid + libigl marching cubes at h and h/2 (a naive baseline; a grid over the node limit is "no output")."""
import json, os, subprocess, sys, time
import numpy as np
import ob_common as oc

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DRIVER = os.path.join(ROOT, "benchmarks", "MeshOffsetThingi", "bin", "Release", "net10.0", "MeshOffsetThingi.dll")
SYSTEM_PYTHON = "/usr/bin/python3"
IGL_MAX_NODES = 20_000_000
CASE_ENV = dict(os.environ, DOTNET_GCHeapHardLimit="0x140000000")      # (as thingi_offset.py: the managed heap capped at 5 GiB of the 7 GiB runner)

def run_child(cmd, timeout, env=None):
    """-> (returncode or 'timeout', stdout, stderr, seconds, peak rss MB of this child (wait4 gives the rusage of this process, not of the largest so far))"""
    import signal, tempfile
    t0 = time.time()
    with tempfile.TemporaryFile("w+") as fo, tempfile.TemporaryFile("w+") as fe:
        p = subprocess.Popen(cmd, stdout=fo, stderr=fe, text=True, env=env)
        rc, rss = None, 0.0
        while True:
            pid, status, ru = os.wait4(p.pid, os.WNOHANG)
            if pid:
                rc = os.waitstatus_to_exitcode(status); rss = ru.ru_maxrss / 1024.0
                break
            if time.time() - t0 > timeout:
                p.kill(); pid, status, ru = os.wait4(p.pid, 0); rc = "timeout"; rss = ru.ru_maxrss / 1024.0
                break
            time.sleep(0.05)
        p.returncode = 0          # (reaped here: Popen must not wait again)
        fo.seek(0); fe.seek(0)
        out, err = fo.read(), fe.read()
    return rc, out, err, time.time() - t0, rss

def ours(mesh_path, mode, fraction, out_path, timeout, variant):
    cmd = ["dotnet", DRIVER, mesh_path, mode, str(fraction), "--no-ref", "--dump", out_path] + (["--refine", "--fallback"] if variant == "refine" else [])
    rc, out, err, s, rss = run_child(cmd, timeout, CASE_ENV)
    row = None
    for l in (out or "").splitlines():
        if l.startswith("{"):
            row = json.loads(l)
    info = {"seconds": round(s, 2), "peak_mb": round(rss)}
    if rc == "timeout":
        return "timeout", info, None
    if row is None:
        return "error", dict(info, error=(err or "")[-200:]), None
    info.update({"status": row.get("status"), "cell": row.get("cell"), "band_certified": row.get("band_certified"), "own_ms": row.get("ms")})
    if row.get("verdict") == "empty":
        return "empty", info, None
    if row.get("status") != "Success" or not os.path.exists(out_path):
        return "no-output", info, None
    return "output", info, oc.read_g3m1(out_path)

def openvdb(in_g3m1, signed_d, h, out_path, timeout):
    rc, out, err, s, rss = run_child([SYSTEM_PYTHON, os.path.join(HERE, "ob_openvdb.py"), in_g3m1, out_path, repr(signed_d), repr(h)], timeout)
    info = {"seconds": round(s, 2), "peak_mb": round(rss), "note": (err or "").strip()[-160:]}
    if rc == "timeout":
        return "timeout", info, None
    if rc != 0:
        return "error", info, None
    V, F = oc.read_g3m1(out_path)
    return ("empty", info, None) if len(F) == 0 else ("output", info, (V, F))

def igl_tool(V0, F0, signed_d, h):
    """libigl signed distance on a dense grid of spacing h + libigl marching cubes at the level signed_d -> ('output'|'empty'|'no-output', info, (V, F))"""
    import igl
    t0 = time.time()
    pad = abs(signed_d) + 2.3719 * h          # (not a multiple of h: the grid must not put nodes exactly on the faces of an axis aligned input, where marching cubes degenerates)
    lo = V0.min(axis=0) - pad; hi = V0.max(axis=0) + pad
    n = np.maximum(np.ceil((hi - lo) / h).astype(np.int64) + 1, 2)
    nodes = int(n[0]) * int(n[1]) * int(n[2])
    if nodes > IGL_MAX_NODES:
        return "no-output", {"note": "grid over the node limit", "nodes": nodes, "seconds": round(time.time() - t0, 2)}, None
    xs, ys, zs = (lo[0] + h * np.arange(n[0]), lo[1] + h * np.arange(n[1]), lo[2] + h * np.arange(n[2]))
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    # index = x + nx * (y + ny * z): the x index runs fastest, so the arrays are flattened in the order (z, y, x)
    GV = np.stack([X.transpose(2, 1, 0).ravel(), Y.transpose(2, 1, 0).ravel(), Z.transpose(2, 1, 0).ravel()], axis=1)
    S = np.empty(len(GV))
    for s in range(0, len(GV), 1_000_000):
        r = _sd(GV[s:s + 1_000_000], V0, F0)
        S[s:s + 1_000_000] = r
    Vo, Fo, _ = igl.marching_cubes(S, GV, int(n[0]), int(n[1]), int(n[2]), float(signed_d))
    info = {"nodes": nodes, "seconds": round(time.time() - t0, 2)}
    if len(Fo) == 0:
        return "empty", info, None
    return "output", info, oc.outward(np.asarray(Vo), np.asarray(Fo, dtype=np.int64))

def _sd(P, V0, F0):
    import igl
    try:
        r = igl.signed_distance(P, V0, F0)
    except TypeError:
        r = igl.signed_distance(P, V0, F0, igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)
    return np.asarray(r[0], dtype=float)
