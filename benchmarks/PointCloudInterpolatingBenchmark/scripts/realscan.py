# The scanner position input (PR #3444) on real range scans with known sensor poses, in one command:
#   python realscan.py <folder with the unpacked Stanford archives>
# Data: Stanford 3D Scanning Repository (https://graphics.stanford.edu/data/3Dscanrep/): Cyberware range scans with a .conf
# file of scan poses, and for some models a reconstruction, used as the truth for the normal signs. Research use with
# acknowledgement; nothing is committed. realscan-results.txt (current folder) holds numbers only: no points, meshes or paths.
# other_side puts the sensor behind each scan: it tells a wrong direction convention from a wrong check.
import os, sys, glob, json, subprocess, tempfile

if len(sys.argv) != 2: sys.exit('usage: python realscan.py <folder with unpacked scan archives>')
import numpy as np, open3d as o3d
from scipy.spatial import cKDTree
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import spacing, write_xyz
PROJECT = os.path.dirname(HERE)
subprocess.run(['dotnet', 'build', PROJECT, '-c', 'Release', '-v', 'q'], check=True)
DLL = os.path.join(PROJECT, 'bin', 'Release', 'net10.0', 'PointCloudInterpolatingBenchmark.dll')

def rotation(q):    # quaternion x y z w
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])

def load(conf):
    scans = []
    for line in open(conf):
        a = line.split()
        if len(a) != 9 or a[0] != 'bmesh': continue
        f = os.path.join(os.path.dirname(conf), a[1])
        if not os.path.exists(f): continue
        P = np.asarray(o3d.io.read_point_cloud(f).points, float)
        if len(P) > 100: scans.append((P, np.array(a[2:5], float), rotation(a[5:9])))
    return scans

def place(scans, inverse):
    """points and sensor directions of every scan in the common frame; the sensor stands on the scan's +z side"""
    out = []
    for P, t, R in scans:
        M = R.T if inverse else R
        out.append((P @ M.T + t, M @ np.array([0.0, 0, 1])))
    return out

def misfit(placed):
    """median distance from a scan's points to the other scans: small only with the right quaternion convention"""
    d = []
    for k, (P, _) in enumerate(placed):
        others = np.vstack([Q for j, (Q, _) in enumerate(placed) if j != k])
        d.append(np.median(cKDTree(others).query(P[::20])[0]))
    return float(np.median(d))

def truth_normals(folder, P, s):
    for f in sorted(glob.glob(folder + '/**/*.ply', recursive=True)):
        name = os.path.basename(f).lower()
        if not (name.endswith('zipper.ply') or name.endswith('vrip.ply')): continue
        m = o3d.io.read_triangle_mesh(f)
        V, F = np.asarray(m.vertices), np.asarray(m.triangles)
        if len(F) == 0: continue
        d, i = cKDTree(V).query(P)
        if np.median(d) > 3 * s: continue           # another frame or another model
        c = V.mean(0)
        if np.einsum('ij,ij->i', V[F[:, 0]] - c, np.cross(V[F[:, 1]] - c, V[F[:, 2]] - c)).sum() < 0: F = F[:, ::-1]
        N = np.zeros_like(V)
        n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        for k in range(3): np.add.at(N, F[:, k], n)
        return N[i], d < 3 * s
    return None, None

def run(tmp, P, S, truth, use):
    xyz = os.path.join(tmp, 'in.xyz'); write_xyz(xyz, P)
    pos = '-'
    if S is not None: pos = os.path.join(tmp, 'pos.xyz'); write_xyz(pos, S)
    if os.path.exists(xyz + '.normals'): os.remove(xyz + '.normals')
    try: p = subprocess.run(['dotnet', DLL, 'scan', xyz, pos], capture_output=True, text=True, timeout=900)
    except subprocess.TimeoutExpired: return 'timeout'
    if p.returncode != 0: return 'error %d' % p.returncode
    line = p.stdout.strip().split('\n')[-1]
    if truth is not None and os.path.exists(xyz + '.normals'):
        N = np.loadtxt(xyz + '.normals')
        line += ' wrong=%.3f' % float((np.einsum('ij,ij->i', N, truth)[use] < 0).mean())
    return line

results = []
with tempfile.TemporaryDirectory() as tmp:
    for conf in sorted(glob.glob(sys.argv[1] + '/**/*.conf', recursive=True)):
        scans = load(conf)
        if len(scans) < 2: continue
        inverse = misfit(place(scans, True)) < misfit(place(scans, False))
        placed = place(scans, inverse)
        P = np.vstack([Q for Q, _ in placed])
        D = np.vstack([np.tile(d, (len(Q), 1)) for Q, d in placed])
        view = np.concatenate([np.full(len(Q), k) for k, (Q, _) in enumerate(placed)])
        rng = np.random.default_rng(3444)
        if len(P) > 100000:
            keep = np.sort(rng.choice(len(P), 100000, replace=False)); P, D, view = P[keep], D[keep], view[keep]
        s = spacing(P); size = float(np.linalg.norm(P.max(0) - P.min(0)))
        truth, use = truth_normals(os.path.dirname(os.path.dirname(os.path.abspath(conf))), P, s)
        S = P + 2 * size * D
        shifted = S.copy()
        for k in range(len(scans)):
            u = rng.normal(size=3); shifted[view == k] += 0.2 * size * u / np.linalg.norm(u)
        row = dict(model=os.path.basename(conf), scans=len(scans), points=len(P), spacing_over_size=s / size,
                   inverse_quaternion=bool(inverse), truth=truth is not None,
                   without_positions=run(tmp, P, None, truth, use), true_positions=run(tmp, P, S, truth, use),
                   mirrored=run(tmp, P, 2 * P - S, truth, use), views_shifted_20_percent=run(tmp, P, shifted, truth, use),
                   other_side=run(tmp, P, P - 2 * size * D, truth, use))
        results.append(row)
        print(json.dumps(row), flush=True)
        open('realscan-results.txt', 'w').write(''.join(json.dumps(x) + '\n' for x in results))
if not results: sys.exit('no .conf file with at least two readable scans found under the folder')
