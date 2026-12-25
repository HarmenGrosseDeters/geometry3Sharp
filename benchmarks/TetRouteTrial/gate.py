"""RUN BRANCH ONLY (#2964): exit 1 on a wrong Success of the route (off or on), a missing canary line or no rows."""
import math, sys


def number(d, k):
    try: return float(d.get(k, "nan"))
    except ValueError: return math.nan


lines = open(sys.argv[1], encoding="ascii").read().splitlines(); n = route = 0; bad = []
for l in lines:
    f = l.split(";")
    if l.startswith("#") or len(f) < 6: continue
    n += 1
    if f[0] not in ("off", "on") or ",Success,ROUTE," not in f[3]: continue
    route += 1; r = f[4].split(","); d = dict(zip(r[1::2], r[2::2]))
    volume = number(d, "exact"); volume = number(d, "ve") if math.isnan(volume) else volume
    if d.get("valid", "").strip() != "yes" or not volume <= 0.05 or not number(d, "dist") <= 0.002: bad.append(l)
print("rows %d, by the route %d, wrong %d" % (n, route, len(bad))); print("\n".join(bad))
sys.exit(1 if bad or n == 0 or "# canaries as expected" not in lines else 0)
