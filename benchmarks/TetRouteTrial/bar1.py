"""RUN BRANCH ONLY (#2964), bar 1: no wrong Success. Exit 1 if a row of rows.csv breaks it, if a canary is not as expected, or if there is no row."""
import math, sys


def number(d, k):
    try: return float(d.get(k, "nan"))
    except ValueError: return math.nan


def volume(d):
    """by exact booleans; the samples only where the exact judge has no answer (open inputs)"""
    e = number(d, "exact"); return number(d, "ve") if math.isnan(e) else e


lines = open(sys.argv[1], encoding="ascii").read().splitlines(); n = route = 0; bad = []
for l in lines:
    f = l.split(";")
    if l.startswith("#") or len(f) < 5: continue
    n += 1
    if ",Success," not in f[3]: continue
    route += 1; r = f[4].split(","); d = dict(zip(r[1::2], r[2::2]))
    if d.get("valid", "").strip() != "yes" or not volume(d) <= 0.05: bad.append(l)
print("rows %d, Success %d, wrong %d" % (n, route, len(bad))); print("\n".join(bad))
sys.exit(1 if bad or n == 0 or "# canaries as expected" not in lines else 0)
