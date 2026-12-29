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
    """-> (returncode or 'timeout', stdout, stderr, seconds, peak rss MB of the child). The peak comes from GNU time (/usr/bin/time -f %M): the rusage of wait4
    carries a high-water mark of the forking Python process (the same figure for every child), so it is not used."""
    import tempfile
    t0 = time.time()
    tf = tempfile.NamedTemporaryFile("w+", delete=False); tf.close()
    wrapped = ["/usr/bin/time", "-f", "%M", "-o", tf.name] + cmd if os.path.exists("/usr/bin/time") else cmd
    try:
        with tempfile.TemporaryFile("w+") as fo, tempfile.TemporaryFile("w+") as fe:
            p = subprocess.Popen(wrapped, stdout=fo, stderr=fe, text=True, env=env, start_new_session=True)
            try:
                p.wait(timeout=timeout); rc = p.returncode
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9); p.wait(); rc = "timeout"
            fo.seek(0); fe.seek(0)
            out, err = fo.read(), fe.read()
        try:
            with open(tf.name) as tfr:
                kb = [l for l in tfr.read().split() if l.isdigit()]
            rss = float(kb[-1]) / 1024.0 if kb else None
        except OSError:
            rss = None
    finally:
        os.unlink(tf.name)
    return rc, out, err, time.time() - t0, rss

def ours(mesh_path, mode, fraction, out_path, timeout, variant):
    cmd = ["dotnet", DRIVER, mesh_path, mode, str(fraction), "--no-ref", "--plain-defaults", "--dump", out_path] + (["--refine", "--fallback"] if variant == "refine" else [])
    rc, out, err, s, rss = run_child(cmd, timeout, CASE_ENV)
    for l in (err or "").splitlines():          # the driver's check of its settings against the defaults belongs in the job log
        if l.startswith(("setting differs", "settings compared")):
            print(l, flush=True)
    row = None
    for l in (out or "").splitlines():
        if l.startswith("{"):
            row = json.loads(l)
    info = {"seconds": round(s, 2), "peak_mb": round(rss) if rss is not None else None}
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
    info = {"seconds": round(s, 2), "peak_mb": round(rss) if rss is not None else None, "note": (err or "").strip()[-160:]}
    if rc == "timeout":
        return "timeout", info, None
    if rc != 0:
        return "error", info, None
    V, F = oc.read_g3m1(out_path)
    return ("empty", info, None) if len(F) == 0 else ("output", info, (V, F))

def igl_tool(in_g3m1, signed_d, h, out_path, timeout):
    """libigl signed distance on a dense grid + libigl marching cubes (ob_igl.py in a child Python of the pip environment): 'output', 'empty', 'no-output' (grid over the node limit), 'error', 'timeout'"""
    rc, out, err, s, rss = run_child([sys.executable, os.path.join(HERE, "ob_igl.py"), in_g3m1, out_path, repr(signed_d), repr(h), str(IGL_MAX_NODES)], timeout)
    info = {"seconds": round(s, 2), "peak_mb": round(rss) if rss is not None else None, "note": (err or "").strip()[-160:]}
    if rc == "timeout":
        return "timeout", info, None
    if rc == 4:
        return "no-output", info, None
    if rc != 0:
        return "error", info, None
    V, F = oc.read_g3m1(out_path)
    return ("empty", info, None) if len(F) == 0 else ("output", info, (V, F))
