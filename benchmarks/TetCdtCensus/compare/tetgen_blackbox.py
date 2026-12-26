#!/usr/bin/env python3
"""One black-box TetGen run (P4(c) comparison, docs/internal/design/TET_CDT_DESIGN.md section 9; owner approval 2026-12-13: binary on runners only, no source read).
Usage: tetgen_blackbox.py <mesh.stl> <id> <variant: p|pY> <timeout_s> <workdir>
Converts the STL (identical-vertex weld, like the census) to .smesh, runs `tetgen -<variant>Q`, and prints one CSV row:
id,variant,status,rc,secs,nin,nout,steiner,ntets  (status OK, TIMEOUT, FAIL, BAD_INPUT). The mesh, the .smesh and the outputs are deleted by the caller."""
import sys, os, struct, subprocess, time

def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else -1
    pts = []
    if n > 0 and len(data) == 84 + 50 * n:
        for i in range(n):
            f = struct.unpack_from("<12f", data, 84 + 50 * i)
            pts += [f[3:6], f[6:9], f[9:12]]
    else:
        for line in data.decode("latin-1").splitlines():
            t = line.split()
            if len(t) == 4 and t[0] == "vertex":
                pts.append(tuple(float(x) for x in t[1:]))
    return pts

def main():
    mesh, mid, variant, to, wd = sys.argv[1:6]
    to = float(to)
    pts = read_stl(mesh)
    idx, verts, tris = {}, [], []
    for i in range(0, len(pts), 3):
        t = []
        for p in pts[i:i + 3]:
            k = idx.get(p)
            if k is None:
                k = idx[p] = len(verts); verts.append(p)
            t.append(k)
        if len(set(t)) == 3: tris.append(t)
    seen, uniq = set(), []
    for t in tris:
        key = tuple(sorted(t))
        if key not in seen: seen.add(key); uniq.append(t)
    if not uniq:
        print("%s,%s,BAD_INPUT,0,0,0,0,0,0" % (mid, variant)); return
    base = os.path.join(wd, "m%s%s" % (mid, variant))
    with open(base + ".smesh", "w") as f:
        f.write("%d 3 0 0\n" % len(verts))
        for i, v in enumerate(verts): f.write("%d %.17g %.17g %.17g\n" % (i, v[0], v[1], v[2]))
        f.write("%d 0\n" % len(uniq))
        for t in uniq: f.write("3 %d %d %d\n" % tuple(t))
    t0 = time.time()
    try:
        quiet = os.environ.get("TETGEN_QUIET", "1") != "0"
        r = subprocess.run(["tetgen", "-%s%s" % (variant, "Q" if quiet else ""), base + ".smesh"], capture_output=True, text=True, timeout=to)
        rc, status = r.returncode, "OK"
    except subprocess.TimeoutExpired:
        print("%s,%s,TIMEOUT,124,%.1f,%d,0,0,0" % (mid, variant, time.time() - t0, len(verts))); return
    secs = time.time() - t0
    node, ele = base + ".1.node", base + ".1.ele"
    nout = ntets = 0
    if rc == 0 and os.path.exists(node) and os.path.exists(ele):
        nout = int(open(node).readline().split()[0]); ntets = int(open(ele).readline().split()[0])
    else:
        status = "FAIL"
    msg = ""
    if not quiet and status == "FAIL":
        tail = [l.strip() for l in (r.stdout + r.stderr).splitlines() if l.strip()][-3:]
        msg = "|".join(tail).replace(",", ";").replace('"', "'")[:240]
    print("%s,%s,%s,%d,%.2f,%d,%d,%d,%d%s" % (mid, variant, status, rc, secs, len(verts), nout, max(0, nout - len(verts)), ntets, ("," + msg) if not quiet else ""))
    if status == "FAIL":
        sys.stderr.write("tetgen rc=%d: %s\n" % (rc, (r.stdout + r.stderr).strip().splitlines()[-1:] ))

main()
