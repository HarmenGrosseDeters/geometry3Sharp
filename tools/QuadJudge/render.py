"""One PNG per model: input, ours, QuadriFlow, QuadWild (smoothed, unsmoothed), two views and two cuts. Not for master."""
import glob, os, sys
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

def load(p):
    V, F = [], []
    if os.path.exists(p):
        for l in open(p):
            t = l.split()
            if t and t[0] == "v": V.append([float(x) for x in t[1:4]])
            elif t and t[0] == "f": F.append([int(x.split("/")[0]) - 1 for x in t[1:]])
    return np.array(V), F

def cut(V, F, ax, c):
    S, d = [], V[:, ax] - c
    d[d == 0] = 1e-12
    for f in F:
        for k in range(1, len(f) - 1):
            i, P = [f[0], f[k], f[k + 1]], []
            for a, b in ((0, 1), (1, 2), (2, 0)):
                x, y = i[a], i[b]
                if d[x] * d[y] < 0: P.append(V[x] + (V[y] - V[x]) * d[x] / (d[x] - d[y]))
            if len(P) == 2: S.append(P)
    return S

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(dst, exist_ok=True)
for path in sorted(glob.glob(os.path.join(src, "*_in.obj"))):
    mid = os.path.basename(path)[:-7]
    M = [load(path)] + [load(os.path.join(src, mid + s + ".obj")) for s in ("_plain", "_crease", "_quadwild", "_quadwild_raw")]
    names = ["input", "ours, option off", "ours, sharp edges on", "QuadWild", "QuadWild unsmoothed"]
    lo, hi = M[0][0].min(0), M[0][0].max(0)
    ext = np.maximum(hi - lo, 1e-9)
    order = np.argsort(ext)
    fig = plt.figure(figsize=(25, 20))
    for k, ((V, F), name) in enumerate(zip(M, names)):
        for row, view in enumerate(((28, -60), (-35, 120))):
            a = fig.add_subplot(4, 5, row * 5 + k + 1, projection="3d")
            a.set_axis_off(); a.set_title(name if F else name + ": no result", fontsize=14)
            if not F: continue
            T = [V[f] for f in F]
            n = np.array([np.cross(t[1] - t[0], t[2] - t[0]) + np.cross(t[2] - t[0], t[-1] - t[0]) for t in T])
            n /= np.linalg.norm(n, axis=1)[:, None] + 1e-30
            s = .25 + .7 * np.clip(n @ np.array([.4, -.5, .77]) * (1 if row == 0 else -1), 0, 1)
            a.add_collection3d(Poly3DCollection(T, facecolors=np.c_[s * .75, s * .85, s], edgecolors="k" if k else "none", linewidths=.25))
            a.set_xlim(lo[0], hi[0]); a.set_ylim(lo[1], hi[1]); a.set_zlim(lo[2], hi[2]); a.set_box_aspect(ext); a.view_init(*view)
        for row, ax in enumerate((order[2], order[0])):
            a = fig.add_subplot(4, 5, (2 + row) * 5 + k + 1)
            o = [x for x in range(3) if x != ax]
            c = lo[ax] + .47 * ext[ax]
            for (W, G), col, w in ((M[0], "0.65", 2.5),) + (((M[k], "r", .9),) if k else ()):
                if G:
                    for seg in cut(W, G, ax, c): a.plot([seg[0][o[0]], seg[1][o[0]]], [seg[0][o[1]], seg[1][o[1]]], color=col, lw=w)
            a.set_aspect("equal"); a.set_title("cut: input grey, result red", fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(dst, mid + ".png"), dpi=80)
    plt.close(fig)
