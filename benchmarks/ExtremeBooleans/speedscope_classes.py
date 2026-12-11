# CPU time of a dotnet-trace Speedscope file by the class and by the method of the deepest geometry3Sharp frame of each CPU
# sample (samples without a geometry3Sharp frame: "(runtime)"), over all threads, as share of all CPU samples. Splits what the
# categories of speedscope_categories.py leave in "rest".
#   python3 speedscope_classes.py <trace.speedscope.json> [n]
import json, sys, collections, re
d = json.load(open(sys.argv[1])); n = int(sys.argv[2]) if len(sys.argv) > 2 else 15
frames = [f["name"] for f in d["shared"]["frames"]]
cls, meth, total = collections.Counter(), collections.Counter(), 0.0
def split(name):
    m = re.match(r"geometry3Sharp!(?:g3|gs)\.([^(]*)\(", name)
    full = m.group(1) if m else name
    c = re.split(r"[.+]", full)[0] if m else name
    return c, full
for p in d["profiles"]:
    stack, last = [], None
    for e in p["events"]:
        t = e["at"]
        if stack and last is not None and t > last and frames[stack[-1]] == "CPU_TIME":
            names = [frames[i] for i in stack]
            total += t - last
            g = [x for x in names if x.startswith("geometry3Sharp!")]
            if g:
                c, f = split(g[-1]); cls[c] += t - last; meth[f] += t - last
            else:
                cls["(runtime)"] += t - last
        last = t
        if e["type"] == "O": stack.append(e["frame"])
        elif stack: stack.pop()
for title, c, k in (("class", cls, n), ("method", meth, 2 * n)):
    print("-- by", title, "of the deepest geometry3Sharp frame")
    for key, v in c.most_common(k): print("%5.1f %%  %s" % (100 * v / total, key[:150]))
