# Probe (never merge): alternating A B B A runs of RepairWebTimingProbe per model, one process per run, one job.
import statistics as st, subprocess, sys
dll_a, dll_b, cases, meshes = sys.argv[1:5]
models = "1A 1B 61A 81A 84A 92A 123B 184A".split()
total = {"A": [], "B": []}
for x in models:
    rows = {"A": [], "B": []}
    for side in "ABBA":
        try:
            p = subprocess.run(["dotnet", dll_a if side == "A" else dll_b, cases, meshes, x[:-1], x[-1]], capture_output=True, text=True, timeout=900)
            line = (p.stdout.strip().splitlines() or ["failed " + str(p.returncode)])[-1]
        except subprocess.TimeoutExpired:
            line = "timeout"
        print("run|", x, side, line, flush=True)
        if line.startswith("total="):
            rows[side].append(dict(f.split("=", 1) for f in line.split()))
    if len(rows["A"]) == 2 and len(rows["B"]) == 2:
        med = lambda s, k: st.median(float(r[k]) for r in rows[s])
        same = len({r["hash"] for s in "AB" for r in rows[s]}) == 1
        print("sum|", x, "solidify", med("A", "solidify"), med("B", "solidify"), "ratio %.3f" % (med("B", "solidify") / max(1, med("A", "solidify"))),
              "total", med("A", "total"), med("B", "total"), "path", rows["A"][0]["path"], "hash_equal", same, flush=True)
