"""fTetWild as a black box (MPL-2.0, pip package pytetwild 0.4.2, defaults): ftetwild.py <faces file> <tets file>. Prints seconds and peak memory in MB. Its source is never read, its output is deleted after the judge."""
import resource
import sys
import time

import numpy as np
import pytetwild

with open(sys.argv[1]) as f:
    rows = f.read().split("\n")
nv, nf = map(int, rows[0].split())
v = np.array([r.split() for r in rows[1:1 + nv]], float)
t = np.array([r.split() for r in rows[1 + nv:1 + nv + nf]], np.int32)
start = time.time()
points, tets = pytetwild.tetrahedralize(v, t, quiet=True)[:2]
seconds = time.time() - start
with open(sys.argv[2], "w") as f:
    f.write(f"{len(points)} {len(tets)}\n")
    f.writelines(" ".join(repr(float(x)) for x in p) + "\n" for p in points)
    f.writelines(" ".join(str(int(x)) for x in q) + "\n" for q in tets)
print(f"{seconds:.1f} {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024}")
