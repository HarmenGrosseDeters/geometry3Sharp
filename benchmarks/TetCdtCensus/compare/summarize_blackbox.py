#!/usr/bin/env python3
"""Summary of the TetGen black-box comparison: summarize_blackbox.py <rows.csv> <census.csv or ->
rows: id,variant,status,rc,secs,nin,nout,steiner,ntets. Prints markdown; exit 1 if the cube canary row is wrong."""
import csv, sys, statistics
rows = [r for r in csv.reader(open(sys.argv[1])) if r and r[0] != "id"]
out = []; p = out.append
bad = []
def f(r, i):
    try: return float(r[i])
    except (ValueError, IndexError): return None
for var in ("p", "pY"):
    rs = [r for r in rows if r[1] == var and r[0] not in ("cube", "112544")]
    p("### TetGen -%sQ on %d models" % (var, len(rs))); p("")
    st = {}
    for r in rs: st[r[2]] = st.get(r[2], 0) + 1
    p("status: " + ", ".join("%s %d" % kv for kv in sorted(st.items())))
    ok = [r for r in rs if r[2] == "OK"]
    if ok:
        secs = sorted(f(r, 4) for r in ok); stv = sorted(f(r, 7) for r in ok)
        q = lambda xs, a: xs[min(len(xs) - 1, int(a * (len(xs) - 1)))]
        p("- seconds (OK only): median %.2f, p90 %.2f, max %.2f" % (statistics.median(secs), q(secs, .9), secs[-1]))
        p("- Steiner points (output points - input vertices): median %d, p90 %d, max %d; models with 0: %d" % (statistics.median(stv), q(stv, .9), stv[-1], sum(1 for x in stv if x == 0)))
    p("")
msgs = {}
for r in rows:
    if len(r) > 9 and r[2] == "FAIL" and r[0] not in ("cube", "112544"): msgs.setdefault((r[1], r[9][:160]), []).append(r[0])
if msgs:
    p("### TetGen messages of failed runs (verbose rerun)"); p("")
    for (var, m), ids in sorted(msgs.items(), key=lambda kv: -len(kv[1])): p("- -%s, %d models: `%s`" % (var, len(ids), m))
    p("")
c = [r for r in rows if r[0] == "cube"]
for r in c:
    # -p (Steiner points on the boundary allowed) must give 0 Steiner points on the cube; -pY is recorded only: run 49442700865 showed TetGen -pY adds 1 point
    # on the cube (assumption "0 for both options" was wrong), so asserting it would make the run invalid for a harmless reason
    if r[1] == "p" and (r[2] != "OK" or r[7] != "0"): bad.append("cube canary %s: %s" % (r[1], r))
    if r[1] == "pY": p("Cube with -pY (recorded, not asserted): status %s, Steiner points %s" % (r[2], r[7])); p("")
if not c: bad.append("no cube canary row")
k = [r for r in rows if r[0] == "112544"]
p("Known-result case 112544 (the design note says TetGen fails on it; the paper's Fig. 13): " + (", ".join("%s %s" % (r[1], r[2]) for r in k) or "no row"))
p("")
p("Notes: black-box TetGen binary from the runner's package manager (version in the log), options `-p` (Steiner points on the boundary allowed) and `-pY` (none on the boundary), `-Q` quiet; wall-clock includes TetGen's own file I/O; the input is the identical-vertex-welded STL with exact-duplicate triangles dropped. TetGen output points include its interior Steiner points. This is a reference for step 1, not a quality claim.")
print(("**INVALID RUN: " + "; ".join(bad) + ".**\n\n" if bad else "") + "\n".join(out))
sys.exit(1 if bad else 0)
