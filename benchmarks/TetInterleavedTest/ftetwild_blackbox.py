# pytetwild 0.4.2 as a black box (needs pyvista). Usage: ftetwild_blackbox.py surface.surf out.tets epsilon; surface.surf from the "export" command, the result is judged with "tets".
import sys, time, numpy as np, pytetwild
inp, out, eps = sys.argv[1], sys.argv[2], float(sys.argv[3])
tok = open(inp).read().split(); nv, nf = int(tok[0]), int(tok[1])
v = np.array(tok[2:2+3*nv], np.float64).reshape(nv, 3)
f = np.array(tok[2+3*nv:], np.int32).reshape(nf, 3)
t0 = time.time()
tv, tt = pytetwild.tetrahedralize(v, f, epsilon=eps, quiet=False, loglevel=2)
print(f"ftetwild eps={eps} {time.time()-t0:.2f}s verts={len(tv)} tets={len(tt)}", flush=True)
with open(out, "w") as w:
    w.write(f"{len(tv)} {len(tt)}\n")
    for p in tv: w.write(f"{p[0]:.17g} {p[1]:.17g} {p[2]:.17g}\n")
    for q in tt: w.write(f"{q[0]} {q[1]} {q[2]} {q[3]}\n")
