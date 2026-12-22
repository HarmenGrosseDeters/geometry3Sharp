#!/usr/bin/env python3
"""#3297 gate 1. Usage: quality_oracle.py <ids file> <10 oracle ids> <workdir>. Per id: the smallest dihedral angle of the input (degrees, interior side);
for the oracle ids also TetGen (black box) with -pq1.4/5 and -pYq1.4/5: tets, 1st percentile and smallest dihedral. Numbers only; meshes are deleted."""
import sys, os, math, subprocess, time, urllib.request
import struct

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

def sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def dot(a, b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def angle(a, b): return math.degrees(math.atan2(math.sqrt(dot(cross(a, b), cross(a, b))), dot(a, b)))

def weld(pts):
    idx, v, t = {}, [], []
    for i in range(0, len(pts), 3):
        q = []
        for p in pts[i:i+3]:
            if p not in idx: idx[p] = len(v); v.append(p)
            q.append(idx[p])
        if len(set(q)) == 3: t.append(q)
    return v, t

def input_min_dihedral(v, t):
    edges = {}
    for f in t:
        n = cross(sub(v[f[1]], v[f[0]]), sub(v[f[2]], v[f[0]]))
        for k in range(3):
            a, b, c = f[k], f[(k+1) % 3], f[(k+2) % 3]
            edges.setdefault((min(a, b), max(a, b)), []).append((a < b, n, c))
    vol = sum(dot(v[f[0]], cross(v[f[1]], v[f[2]])) for f in t)
    best, open_edges = 360.0, 0
    for (a, b), fs in edges.items():
        if len(fs) != 2 or fs[0][0] == fs[1][0]: open_edges += 1; continue
        n1, n2, c2 = fs[0][1], fs[1][1], fs[1][2]
        bend = angle(n1, n2)
        convex = (dot(n1, sub(v[c2], v[a])) < 0) == (vol > 0)
        best = min(best, 180 - bend if convex else 180 + bend)
    return best, open_edges

def tet_angles(node, ele):
    p = {}
    for line in open(node).read().split('\n')[1:]:
        w = line.split()
        if len(w) >= 4 and w[0] != '#': p[int(w[0])] = tuple(map(float, w[1:4]))
    mins = []
    for line in open(ele).read().split('\n')[1:]:
        w = line.split()
        if len(w) < 5 or w[0] == '#': continue
        q = [p[int(x)] for x in w[1:5]]
        best = 180.0
        for i in range(4):
            for j in range(i+1, 4):
                k, l = [x for x in range(4) if x not in (i, j)]
                e = sub(q[j], q[i])
                best = min(best, angle(cross(e, sub(q[k], q[i])), cross(e, sub(q[l], q[i]))))
        mins.append(best)
    mins.sort()
    return len(mins), mins[len(mins)//100], mins[0]

def tetgen(v, t, flags, base):
    with open(base + '.smesh', 'w') as f:
        f.write('%d 3 0 0\n' % len(v))
        for i, p in enumerate(v): f.write('%d %.17g %.17g %.17g\n' % ((i,) + tuple(p)))
        f.write('%d 0\n' % len(t))
        for q in t: f.write('3 %d %d %d\n' % tuple(q))
    t0 = time.time()
    try: r = subprocess.run(['tetgen', '-' + flags + 'Q', base + '.smesh'], capture_output=True, timeout=120)
    except subprocess.TimeoutExpired: return 'TIMEOUT,,,,120'
    s = time.time() - t0
    if r.returncode != 0 or not os.path.exists(base + '.1.ele'): return 'FAIL,,,,%.1f' % s
    n, p1, worst = tet_angles(base + '.1.node', base + '.1.ele')
    for x in ('.1.node', '.1.ele', '.1.face', '.1.edge', '.smesh'):
        if os.path.exists(base + x): os.remove(base + x)
    return 'OK,%d,%.4g,%.4g,%.1f' % (n, p1, worst, s)

ids, oracle, wd = open(sys.argv[1]).read().split(), sys.argv[2].split(), sys.argv[3]
cube = [(x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)]
faces = [(0,2,3),(0,3,1),(4,5,7),(4,7,6),(0,1,5),(0,5,4),(2,6,7),(2,7,3),(0,4,6),(0,6,2),(1,3,7),(1,7,5)]
print('canary,input_min_dihedral,%.4g,open_edges,%d' % input_min_dihedral(cube, faces))
print('canary,pq,' + tetgen(cube, faces, 'pq1.4/5', wd + '/c'), flush=True)
for i in ids:
    if not i.isdigit(): sys.exit('bad id')
    try:
        path = '%s/%s.stl' % (wd, i)
        urllib.request.urlretrieve('https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/%s.stl' % i, path)
        v, t = weld(read_stl(path)); os.remove(path)
    except Exception as e:
        print('%s,MISSING,%s' % (i, type(e).__name__)); continue
    print('%s,input_min_dihedral,%.4g,open_edges,%d' % ((i,) + input_min_dihedral(v, t)), flush=True)
    if i in oracle:
        for name, flags in (('pq', 'pq1.4/5'), ('pYq', 'pYq1.4/5')):
            print('%s,%s,%s' % (i, name, tetgen(v, t, flags, '%s/%s%s' % (wd, i, name))), flush=True)
