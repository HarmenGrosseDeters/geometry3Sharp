#!/usr/bin/env python3
"""#4491: the leftover cure on fresh web models (Objaverse, CC-BY and CC0), off against on at two work limits.

  fresh.py run --dll geometry3Sharp.Tests.dll --from N --count C --shard K --shards M --minutes T --out rows.tsv
  fresh.py sum rows.tsv...

The committed random list over all shards is read from its END (other studies read it from the start). Models are fetched into a temporary folder and
deleted after use. Rows hold counts and times, no geometry."""
import argparse, math, os, re, subprocess, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "RealDataModulesThingi"))
import scanned_sets as ss
THINGI = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/%s.stl"


def tool(a, args, timeout, dll=None):
    try:
        r = subprocess.run(["dotnet", dll or a.dll] + args, capture_output=True, text=True, timeout=timeout)
        return r.stdout, "ok" if r.returncode == 0 else "exit %d" % r.returncode
    except subprocess.TimeoutExpired as e:
        return (e.stdout or b"").decode() if isinstance(e.stdout, (bytes, type(None))) else e.stdout, "timeout"


def model(a, d, m, other, out, mode=""):
    save = os.path.join(d, "audit"); os.makedirs(save, exist_ok=True); t0 = time.time()
    text, end = tool(a, ["fresh", os.path.join(d, "m"), m, other, save] + ([mode] if mode else []), 360); rows = [l for l in text.splitlines() if l.startswith(("FRESH\t", "MOVE\t"))]
    if mode and a.old:      # the version before on the same model: only its rows, for the comparison
        with tempfile.TemporaryDirectory() as s2: rows += ["OLD" + l[5:] for l in tool(a, ["fresh", os.path.join(d, "m"), m, other, s2, "once"], 240, a.old)[0].splitlines() if l.startswith("FRESH\t")]
    for f in sorted(os.listdir(save))[:2 if mode else None]:     # (an audit takes up to a minute: with both versions two per model)
        p = os.path.join(save, f); q = subprocess.run([sys.executable, os.path.join(HERE, "audit.py"), p], capture_output=True, text=True); os.remove(p)
        x = re.search(r"distance to the unrepaired result (\S+) and back (\S+)", q.stdout)
        rows.append("AUDIT\t%s\t%s\t%s" % (f[:-4], "PASS" if q.stdout.rstrip().endswith("PASS") else "FAIL " + (q.stdout or q.stderr).strip()[-300:].replace("\t", " ").replace("\n", " "), "%s\t%s" % x.groups() if x else "\t"))
    rows.append("MODEL\t%s\t%s\t%.0f" % (m, end, time.time() - t0)); out.write("\n".join(rows) + "\n"); out.flush()
    return rows


def run(a):
    meta, paths = ss.web_list(); sel = ss.select_objaverse(meta, paths, 100, a.max_faces); ids = [k for k in meta if k in sel][::-1]
    ids = ids[a.first:a.first + a.count // 2 * 2]; jobs = [(k, ids[i ^ 1]) for i, k in enumerate(ids) if i // 2 % a.shards == a.shard]; stop = time.time() + 60 * a.minutes
    with tempfile.TemporaryDirectory() as d, open(a.out, "w") as out:
        md = os.path.join(d, "m"); os.makedirs(md)
        # canaries: a leftover that both limits cure, one that only the high limit cures, and two false cures that the audit must refuse
        for c, kind, want in (("1211692", "rotI", ("0", "1", "1")), ("1619332", "rotU", ("0", "0", "1"))):
            ss.download(THINGI % c, os.path.join(md, c + ".stl")); rows = model(a, d, c, "-", out); f = [r.split("\t") for r in rows if r.startswith("FRESH\t%s_%s\t" % (c, kind))]
            got = tuple(f[0][i] for i in (5, 9, 13)) if f else None; bad = [r for r in rows if r.startswith("AUDIT") and "\tPASS" not in r]
            print("canary", c, got, "as expected" if got == want and not bad else "WRONG " + str(bad), flush=True)
            if got != want or bad: sys.exit(3)
        for c in ("56483",):
            ss.download(THINGI % c, os.path.join(md, c + ".stl")); spec = os.path.join(d, "spec.json"); save = os.path.join(d, "false"); os.makedirs(save)
            open(spec, "w").write('[{"id":"%s_rotU","split":"x","source":"real","family":"thingi_rot","params":"%s:Union"}]' % (c, c))
            tool(a, ["evaluate", "--specs", spec, "--thingi-dir", md, "--save", save, "--arms", "cure,false"], 600); n = 0
            for f in sorted(x for x in os.listdir(save) if "_false" in x):
                q = subprocess.run([sys.executable, os.path.join(HERE, "audit.py"), os.path.join(save, f)], capture_output=True, text=True); n += "PASS" not in q.stdout.rstrip()[-6:] and len(q.stdout) > 0
            print("canary false cures refused:", n, "of 2", flush=True)
            if n != 2: sys.exit(3)
        for f in os.listdir(md): os.remove(os.path.join(md, f))
        for n, (m, other) in enumerate(jobs):
            if time.time() > stop: print("time is up after", n, "of", len(jobs)); break
            try:
                for x in (m, other): ss.download(ss.HF + "/" + sel[x][0], os.path.join(md, x + ".glb"))
                model(a, d, m, other, out, a.mode)
            except (Exception, SystemExit) as e: out.write("MODEL\t%s\tnot loaded %s\t0\n" % (m, type(e).__name__))
            for f in os.listdir(md): os.remove(os.path.join(md, f))
            if n % 10 == 9: print(n + 1, "of", len(jobs), flush=True)


def wilson(k, n):
    if n == 0: return 0.0, 1.0
    z, p = 1.96, k / n; c = p + z * z / (2 * n); w = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)); return (c - w) / (1 + z * z / n), (c + w) / (1 + z * z / n)


def total(a):
    F, A, M, O, V = [], [], [], {}, []
    for p in a.rows:
        for l in open(p):
            f = l.rstrip("\n").split("\t"); 
            if f[0] == "OLD": O[f[1]] = f; continue
            if f[0] == "MOVE": V.append(f); continue
            (F if f[0] == "FRESH" else A if f[0] == "AUDIT" else M).append(f)
    web = lambda f: len(f[1].split("_")[0]) == 32
    F = [f for f in F if web(f)]; A = [f for f in A if web(f)]; M = [f for f in M if len(f[1]) == 32]
    by = {s: [f for f in F if f[2] == s] for s in ("clean", "leftover", "marked", "none")}
    print("models %d (not finished %d); booleans %d: %s" % (len(M), sum(f[2] != "ok" for f in M), len(F), ", ".join("%s %d" % (s, len(x)) for s, x in by.items())))
    print("clean ones changed:", sum(f[17] != "same" for f in by["clean"]))
    L = by["leftover"]; one = {}
    for f in L: one.setdefault(f[1].split("_")[0], f)
    allL, allF, allM = L, F, by["marked"]
    for name, c in ((("now", 9), ("before", 13), ("without", 19)) if V else (("3 million", 9), ("12.5 million", 13), ("1 million (second half only)", 19))):
        L = [f for f in allL if len(f) > c]; F = [f for f in allF if len(f) > c]; by["marked"] = [f for f in allM if len(f) > c]; one = {}
        for f in L: one.setdefault(f[1].split("_")[0], f)
        for what, X in (("all leftovers", L), ("one per model", list(one.values())), ("open", [f for f in L if f[4] == "0"]), ("closed", [f for f in L if f[4] == "1"])):
            k = sum(f[c] == "1" for f in X); lo, hi = wilson(k, len(X)); print("%s, %s: %d of %d clean (%.0f %%, 95 %% range %.0f to %.0f)" % (name, what, k, len(X), 100 * k / max(1, len(X)), 100 * lo, 100 * hi))
        def worse(f):
            x, y = f[6].split(","), f[c + 1].split(","); return len(y) < 6 or any(int(p) < int(q) for p, q in zip(x, y))
        print("%s: worse in a kind %d; without a result %d" % (name, sum(worse(f) for f in L + by["marked"]), sum(f[c + 1] == "-" for f in L + by["marked"])))
        d = sorted(int(f[c + 2]) - int(f[7]) for f in L + by["marked"]); t = sum(int(f[7]) for f in F); fail = sorted(int(f[c + 2]) - int(f[7]) for f in L if f[c] == "0")
        print("%s: booleans %.0f s, added for unclean ones %.0f s (%.1f %%), longest single %.1f s, failed tries median %.1f s" % (name, t / 1000, sum(d) / 1000, 100 * sum(d) / max(1, t), max(d, default=0) / 1000, (fail[len(fail) // 2] if fail else 0) / 1000))
    if O:       # both versions on the same leftovers
        P = [(f, O[f[1]]) for f in allL if f[1] in O]; both = sum(f[19] == "1" and o[19] == "1" for f, o in P)
        print("old and new version on the same %d leftovers: old clean %d, new clean %d, both %d; only old: %s" % (len(P), sum(o[19] == "1" for f, o in P), sum(f[19] == "1" for f, o in P), both, [f[1][:8] + f[1][32:] for f, o in P if o[19] == "1" and f[19] != "1"]))
        print("without the option different between the versions:", sum(f[2] != o[2] or f[6] != o[6] for f, o in P), "; old version added %.0f s to these, new %.0f s" % (sum(int(o[21]) - int(o[7]) for f, o in P) / 1000, sum(int(f[21]) - int(f[7]) for f, o in P) / 1000))
    ok = {f[1]: f for f in allL if f[9] == "1" and f[13] == "1" and f[19] == "1"}; med = lambda x: sorted(x)[len(x) // 2] if x else 0.0
    V = [f for f in V if f[1] in ok and len(f) > 23 and "-" not in f[2:12] + f[18:23]]; print("moves: %d cured by all" % len(V))
    for name, i in (("largest move over the diagonal", 0), ("largest move over the bound", 1), ("mean move of the moved points over the bound", 2), ("volume change over the diagonal cubed", 3), ("volume change over the volume", 4)):
        W = [[float(f[k + i]) for f in V] for k in (2, 7, 18)]
        print("%s: " % name + "; ".join("%s median %.3g, 90 %% %.3g, most %.3g" % (t, med(n), (sorted(n) or [0])[int(len(n) * .9)], max(n, default=0)) for t, n in zip(("now", "before", "without"), W)) + "; now larger than before %d, than first %d" % (sum(p > q for p, q in zip(W[0], W[1])), sum(p > q for p, q in zip(W[0], W[2]))))
    X = [f for f in V if "-" not in f[15:18] + f[23:24]]
    for name, i in (("without the cure", 15), ("now", 16), ("before", 17), ("without", 23)):
        n = sorted(float(f[i]) for f in X); print("volume against the exact result over the diagonal cubed, %d, %s: median %.3g, 90 %% %.3g, most %.3g" % (len(X), name, med(n), (n or [0])[int(len(n) * .9)], max(n, default=0)))
    long = [f for f in V if float(f[3]) > float(f[19]) / 2]; print("move more than half as long as the first one: %d" % len(long))
    for f in long: print("  %s: move %s of the bound (first %s); volume against the exact result %s without, %s now, %s first" % (f[1], f[3], f[19], f[15], f[16], f[23]))
    for name, c in (("now", 11), ("before", 15), ("without", 21)):
        for what, Y in (("all booleans", allF), ("where the cure acts", allL + allM)):
            t, d2 = sum(int(f[7]) for f in Y), sum(int(f[c]) - int(f[7]) for f in allL + allM); print("time, %s, %s: %.0f s, added %.1f s = %.1f %%" % (name, what, t / 1000, d2 / 1000, 100 * d2 / max(1, t)))
    P = [f for f in allL if len(f) > 21]
    for x, y, c, d in (("before", "now", 13, 9), ("without", "now", 19, 9)): print("cured %s and not %s: %s; the other way round %d" % (x, y, [f[1][:8] + f[1][32:] for f in P if f[c] == "1" and f[d] != "1"], sum(f[c] != "1" and f[d] == "1" for f in P)))
    print("not clean both times, more of a kind now than before:", sum(any(int(p) > int(q) for p, q in zip(f[10].split(","), f[14].split(","))) for f in P if f[9] != "1" and f[13] != "1"), "less of a kind:", sum(any(int(p) < int(q) for p, q in zip(f[10].split(","), f[14].split(","))) for f in P if f[9] != "1" and f[13] != "1"))
    for name, lo, hi in (("up to 2,000", 0, 2000), ("up to 20,000", 0, 20000), ("over 20,000", 20001, 10 ** 9)):
        X = [f for f in allF if f[2] in ("clean", "leftover", "marked") and len(f) > 22 and lo <= int(f[22]) <= hi]; t = sum(int(f[7]) for f in X); Y = [f for f in X if f[2] != "clean"]
        print("models %s triangles: %d booleans, %d unclean, %.1f s; added now %.1f %%, before %.1f %%, without %.1f %%; clean ones %.1f %%" % (name, len(X), len(Y), t / 1000, *(100 * sum(int(f[c]) - int(f[7]) for f in Y) / max(1, t) for c in (11, 15, 21)), 100 * sum(int(f[11]) - int(f[7]) for f in X if f[2] == "clean") / max(1, t)))
    print("not clean now and before: %d; more defects in sum now %d, fewer %d" % ((lambda Z, n: (len(Z), sum(n(f[10]) > n(f[14]) for f in Z), sum(n(f[10]) < n(f[14]) for f in Z)))([f for f in P if f[9] != "1" and f[13] != "1"], lambda x: sum(int(i) for i in x.split(","))))) 
    print("clean ones: %.0f s off, %.0f s on" % (sum(int(f[7]) for f in by["clean"]) / 1000, sum(int(f[11]) for f in by["clean"]) / 1000))
    bad = [f for f in A if f[2] != "PASS"]; print("audited %d, not passed %d" % (len(A), len(bad)))
    for f in bad: print("  ", f)


def main():
    ap = argparse.ArgumentParser(); s = ap.add_subparsers(dest="cmd", required=True); r = s.add_parser("run")
    r.add_argument("--dll", required=True); r.add_argument("--old", default=""); r.add_argument("--mode", default=""); r.add_argument("--from", dest="first", type=int, default=0); r.add_argument("--count", type=int, required=True); r.add_argument("--shard", type=int, default=0); r.add_argument("--shards", type=int, default=1)
    r.add_argument("--minutes", type=float, default=22); r.add_argument("--max-faces", type=int, default=50000); r.add_argument("--out", required=True); t = s.add_parser("sum"); t.add_argument("rows", nargs="+")
    a = ap.parse_args(); {"run": run, "sum": total}[a.cmd](a)


if __name__ == "__main__":
    main()
