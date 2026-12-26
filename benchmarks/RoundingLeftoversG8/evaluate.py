#!/usr/bin/env python3
"""The registered evaluation of #3913, step 4: every case of a set with all arms (evaluate), each cure judged by the separate audit (audit.py).

  evaluate.py run --dll RoundingLeftoversG8.dll --set heldout_default.json --shard K --shards M --out rows.tsv
  evaluate.py sum rows.tsv...

Models are fetched into a temporary folder and deleted after use. Rows hold counts and times, no geometry."""
import argparse, collections, json, os, re, struct, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from draw import BASE, fetch  # noqa: E402

CANARY = [{"id": "56483_rotU", "split": "canary", "source": "real", "family": "thingi_rot", "params": "56483:Union"},
          {"id": "56483_self", "split": "canary", "source": "real", "family": "thingi_self", "params": "56483:Union"}]
CANARY_WANT = {"56483_rotU": "CURED", "56483_self": "not a leftover"}


def span(lines, tri):
    """the longest side of a triangle of the cure, squared"""
    if not hasattr(span, "at") or span.of is not lines:
        span.of = lines; span.at = {l.split()[1]: [struct.unpack("<d", struct.pack("<Q", int(h, 16) & (2 ** 64 - 1)))[0] for h in l.split()[3:]] for l in lines if l.startswith("av ")}
    p = [span.at[v] for v in tri.split()[1:]]
    return max(sum((x - y) ** 2 for x, y in zip(p[i], p[i - 1])) for i in range(3))


def shell(lines, tri):
    """a closed flat pyramid over the middle of a triangle, 0.2 to 0.4 limits above it"""
    span(lines, tri); lim = float(lines[0].split()[1]); q = [span.at[v] for v in tri.split()[1:]]; m = [sum(x) / 3 for x in zip(*q)]
    u, w = ([a - b for a, b in zip(q[i], q[0])] for i in (1, 2)); n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]; z = sum(x * x for x in n) ** .5
    up = lambda p, h: [x + h * lim * y / z for x, y in zip(p, n)]; c = [up([.5 * (x + y) for x, y in zip(p, m)], .2) for p in q] + [up(m, .4)]
    hexed = lambda x: struct.pack(">d", x).hex()
    ids = [2000000000 + i for i in range(4)]
    return ["av %d %d %s" % (i, i, " ".join(map(hexed, p))) for i, p in zip(ids, c)] + ["at %d %d %d" % tuple(ids[i] for i in t) for t in ((0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3))]


def case(a, spec, tmp, arms=None):
    d = os.path.join(tmp, "m"); s = os.path.join(tmp, "s"); os.makedirs(d, exist_ok=True); os.makedirs(s, exist_ok=True); rows = []
    try:
        for x in spec["params"].split(":")[0].split(","):
            if not fetch(BASE + "raw_meshes/%s.stl" % x, os.path.join(d, x + ".stl")):
                return [(spec["id"], "base", "not loaded")]
        p = os.path.join(tmp, "spec.json"); json.dump([spec], open(p, "w"))
        try:
            r = subprocess.run(["dotnet", a.dll, "evaluate", "--specs", p, "--thingi-dir", d, "--only", spec["id"], "--save", s, "--arms", arms or a.arms], capture_output=True, text=True, timeout=a.timeout)
            text = r.stdout; end = "" if r.returncode == 0 else "exit %d" % r.returncode
        except subprocess.TimeoutExpired as e:
            text = e.stdout.decode() if isinstance(e.stdout, bytes) else e.stdout or ""; end = "timeout"
        rows = [tuple(l.split("\t")[1:4]) for l in text.splitlines() if l.startswith("EVAL\t")]
        if end:
            rows.append((spec["id"], "end", end))
        cured = os.path.join(s, spec["id"] + ".txt")
        if "false" in (arms or a.arms) and os.path.exists(cured):                # a third false cure: one triangle of the cure is missing
            L = open(cured).read().split("\n"); k = max((i for i, l in enumerate(L) if l.startswith("at ")), key=lambda i: span(L, L[i]))
            open(os.path.join(s, spec["id"] + "_false3.txt"), "w").write("\n".join(L[:k] + L[k + 1:]))
            # three more (blind counter-review): that triangle turned, all triangles turned, and a thin closed shell inside the limit above it
            turn = lambda l: "at " + " ".join(l.split()[i] for i in (2, 1, 3))
            open(os.path.join(s, spec["id"] + "_false4.txt"), "w").write("\n".join(L[:k] + [turn(L[k])] + L[k + 1:]))
            open(os.path.join(s, spec["id"] + "_false5.txt"), "w").write("\n".join(turn(l) if l.startswith("at ") else l for l in L))
            open(os.path.join(s, spec["id"] + "_false6.txt"), "w").write("\n".join(L[:-1] + shell(L, L[k])) + "\n")
        for f in sorted(os.listdir(s)):
            try:
                r = subprocess.run([sys.executable, os.path.join(HERE, "audit.py"), os.path.join(s, f)], capture_output=True, text=True, timeout=a.timeout)
                rows.append((spec["id"], which(f), r.stdout.strip() or "FAIL no output " + " ".join(r.stderr.split())[-200:]))
            except subprocess.TimeoutExpired:
                rows.append((spec["id"], which(f), "FAIL timeout"))
        return rows
    finally:
        for x in (d, s):
            for f in os.listdir(x):
                os.remove(os.path.join(x, f))


def which(f):
    return "audit" + next((x for x in ("_retry3", "_both", "_lib", "_split", "_charge", "_new", "_false1", "_false2", "_false3", "_false4", "_false5", "_false6") if x + "." in f), "")


def result(rows):
    """One case: not a leftover, CURED (audit passed), FALSE CURE (audit failed) or not cured."""
    by = {arm: t for _, arm, t in rows}
    if not by.get("base", "").startswith("leftover"):
        return "not a leftover"
    return "not cured" if not by.get("cure", "").startswith("CURED") else "CURED" if by.get("audit", "").endswith("PASS") else "FALSE CURE"


def run(a):
    specs = json.load(open(a.set))
    with tempfile.TemporaryDirectory() as tmp:
        for c in CANARY:
            rows = case(a, c, tmp, "cure,false"); got = result(rows); false = [t.endswith("FAIL") for _, arm, t in rows if "_false" in arm]
            print(*(" | ".join(r) for r in rows if r[1].startswith("audit")), sep="\n"); print("canary %s: %s; false cures refused by the audit: %d of %d" % (c["id"], got, sum(false), len(false)), flush=True)
            if got != CANARY_WANT[c["id"]] or not all(false) or len(false) != (6 if got == "CURED" else 0):
                sys.exit("canary WRONG")
        with open(a.out, "w") as out:
            for i, s in enumerate(specs):
                if i % a.shards == a.shard:
                    for r in case(a, s, tmp):
                        out.write("\t".join(r) + "\n"); out.flush()


def total(a):
    by = collections.OrderedDict()
    for p in a.rows:
        for l in open(p):
            f = tuple(l.rstrip("\n").split("\t")); by.setdefault(f[0], []).append(f)
    res = {k: result(v) for k, v in by.items()}; L = [k for k in by if res[k] != "not a leftover"]
    arm = lambda k, x: next((t for _, y, t in by[k] if y == x), "")
    print("cases %d: %s" % (len(by), ", ".join("%s %d" % c for c in collections.Counter(res.values()).most_common())))
    print("RoundingRetryOrders = 3: clean %d of %d, passed the audit %d" % (sum(arm(k, "retry3").startswith("clean") for k in L), len(L), sum(arm(k, "audit_retry3").endswith("PASS") for k in L)))
    for x in ("next_uncured", "next_cured"):
        print("%s: %s" % (x, ", ".join("%s %d" % c for c in collections.Counter((arm(k, x).split() or ["-"])[0] for k in L if res[k] == "CURED").most_common())))
    ms = lambda t, n: float((re.search(n, t) or [0, "nan"])[1])
    for k in L:
        c = arm(k, "cure"); print("%s | %s | repair %.0f ms, cure %.0f ms" % (k, res[k], ms(arm(k, "base"), r"repair_ms=(\d+)"), sum(ms(c, n) for n in (r"edits (\d+) ", r"moves (\d+) ", r"gate (\d+) "))))
    print()
    for k in by:
        for f in by[k]:
            print(" | ".join(f))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("--dll", required=True); r.add_argument("--set", required=True); r.add_argument("--shard", type=int, default=0); r.add_argument("--shards", type=int, default=1)
    r.add_argument("--timeout", type=float, default=900); r.add_argument("--arms", default="cure,retry3,next"); r.add_argument("--out", required=True)
    s = sub.add_parser("sum"); s.add_argument("rows", nargs="+")
    a = ap.parse_args(); (run if a.cmd == "run" else total)(a)
