# The narrow test of issue #887 on real object scans, and the refusal reasons of issue #3426, in one command:
#   python real3d.py <path to real3d-ad-ply.zip>
# Data: Real3D-AD, camera source scans, CC BY 4.0 (https://github.com/M-3LAB/Real3D-AD). Scans are unpacked into a temporary
# folder that is removed at the end. real3d-results.txt (current folder) holds numbers only: no points, meshes or paths.
import os, sys, json, time, shutil, subprocess, tempfile, zipfile, re

if len(sys.argv) != 2: sys.exit('usage: python real3d.py <real3d-ad-ply.zip>')
import numpy as np, open3d as o3d
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import judge, spacing, write_xyz, write_obj

PROJECT = os.path.dirname(HERE)
subprocess.run(['dotnet', 'build', PROJECT, '-c', 'Release', '-v', 'q'], check=True)
DLL = os.path.join(PROJECT, 'bin', 'Release', 'net10.0', 'PointCloudInterpolatingBenchmark.dll')

def lib(mode, i, o='-', limit=600):
    try: p = subprocess.run(['dotnet', DLL, mode, i, o], capture_output=True, text=True, timeout=limit)
    except subprocess.TimeoutExpired: return 'timeout', limit
    if p.returncode != 0: return 'error %d' % p.returncode, None
    line = p.stdout.strip().split('\n')[-1]
    if mode in ('why', 'selfint'): return line, None
    status, ms = line.rsplit(';', 1); return status, int(ms) / 1000

def natural(name): return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', name.lower())]

def pick(names):
    """first training scan (by file name) of each category; categories in name order, at most 10"""
    by = {}
    for n in names:
        parts = n.replace('\\', '/').split('/')
        if not n.lower().endswith('.ply') or parts[-1].startswith('.') or '__MACOSX' in parts or len(parts) < 2: continue
        train = [k for k, x in enumerate(parts[:-1]) if x.lower() == 'train']
        template = 'template' in parts[-1].lower() or 'prototype' in parts[-1].lower()
        if train and train[0] > 0: category = parts[train[0] - 1]
        elif template: category = parts[-2]
        else: continue
        by.setdefault(category, []).append(n)
    return [(c, sorted(by[c], key=natural)[0]) for c in sorted(by)][:10]

results = []
with zipfile.ZipFile(sys.argv[1]) as z, tempfile.TemporaryDirectory() as tmp:
    chosen = pick(z.namelist())
    if not chosen:
        sys.exit('no training scans found. First entries of the zip:\n' + '\n'.join(z.namelist()[:30]))
    for category, member in chosen:
        ply = os.path.join(tmp, 'scan.ply')
        with z.open(member) as src, open(ply, 'wb') as dst: shutil.copyfileobj(src, dst)
        P = np.asarray(o3d.io.read_point_cloud(ply).points, float)
        row = dict(category=category, file=os.path.basename(member), raw_points=len(P))
        if len(P) < 100:
            row['error'] = 'no points read'; results.append(row); print(row); continue
        rng = np.random.default_rng(887)
        if len(P) > 100000: P = P[np.sort(rng.choice(len(P), 100000, replace=False))]    # file order is kept
        held_mask = np.zeros(len(P), bool); held_mask[rng.choice(len(P), len(P) // 10, replace=False)] = True
        held, P = P[held_mask], P[~held_mask]
        s = spacing(P); row.update(points=len(P), spacing=s)
        xyz = os.path.join(tmp, 'in.xyz'); write_xyz(xyz, P)
        row['normals'] = lib('why', xyz)[0]
        for method in ('co3ne', 'c1', 'bpa'):
            out = os.path.join(tmp, method + '.obj')
            if os.path.exists(out): os.remove(out)
            if method == 'bpa':
                t = time.time()
                pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
                pc.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(16)); pc.orient_normals_consistent_tangent_plane(16)
                m = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(pc, o3d.utility.DoubleVector([s, 2 * s, 4 * s]))
                status, seconds = 'ok', time.time() - t
                write_obj(out, np.asarray(m.vertices), np.asarray(m.triangles))
            else:
                status, seconds = lib(method, xyz, out)
            r = dict(status=status.split(' ')[0], seconds=seconds)
            if os.path.exists(out):
                r.update(judge(out, P, held=held))
                r['self_intersections'] = lib('selfint', out)[0]
            row[method] = r
        results.append(row)
        print(json.dumps(row, default=float), flush=True)
        open('real3d-results.txt', 'w').write(''.join(json.dumps(x, default=float) + '\n' for x in results))

# stop rule of issue #887 for the narrow use (Co3Ne without filling)
def fails(r):
    c = r.get('co3ne', {})
    return bool('holes' not in c or c['holes'] > 0.05 or c['far_area'] > 0.01 or c['nm_edges'] or c['nm_verts'] or (c['seconds'] or 0) > 5)
failed = sum(map(fails, results))
crossing = sum(str(r.get('co3ne', {}).get('self_intersections', '0')) != '0' for r in results)
verdict = 'stop rule: %d of %d scans fail a limit (more than 2 stops), %d cross themselves (more than 5 stops)' % (failed, len(results), crossing)
print(verdict)
open('real3d-results.txt', 'a').write(verdict + '\n')
