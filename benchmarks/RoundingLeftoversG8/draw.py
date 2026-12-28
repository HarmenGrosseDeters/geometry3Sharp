#!/usr/bin/env python3
"""Fresh real leftovers of the exact boolean's rounding (#3913, step 2): a seeded draw of Thingi10K models, their booleans, and the split.

  draw.py run --dll RoundingLeftoversG8.dll --seed S --count N --shard K --shards M --tight-every T --out rows.tsv
  draw.py split --seed S --out DIR rows.tsv...     writes study.json and heldout.json; prints the totals and the study half only

Models are fetched from huggingface into a temporary folder and deleted after use. Rows hold counts and times, no geometry."""
import argparse, collections, csv, hashlib, json, os, random, subprocess, sys, tempfile, time, urllib.request

BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/"
# models that this study or the prototype's author has already looked at: none of them may come back as a fresh one
SEEN = set("""101451 1102667 131152 1368057 144644 190679 190814 198564 20612 42327 486343 498458 56483 103357 110597 12000 12961 14748 14914 17459
20504 21005 24981 25000 37093 454346 462535 48099 48419 51910 52635 57421 80000 90429 97658 98006 72609 1005281 838003 357788""".split())
CANARY = [("56483", "1005281", {"self": "clean", "rotU": "leftover", "pairU": "clean"})]
COLS = "id family params state I D FC CC removed_resolvable scale_disparity limit closed triangles ms note".split()


def fetch(url, path):
    for k in range(4):
        try:
            urllib.request.urlretrieve(url, path)
            return True
        except Exception as e:                              # a network fault is retried, then counted as "not loaded"
            last = e; time.sleep(3 * 2 ** k)
    print("fetch failed: %s %s" % (os.path.basename(path), last), file=sys.stderr)
    return False


DRAWN = [(3913, 3000), (391351, 2000), (391352, 2000), (391353, 2000)]     # seeds and sizes of the draws so far


def draw(seed, count, low, high, tmp):
    p = os.path.join(tmp, "meta.csv")
    if not fetch(BASE + "metadata/geometry_data.csv", p):
        sys.exit("no metadata")
    ids = sorted(r["file_id"] for r in csv.DictReader(open(p)) if low <= int(float(r["num_faces"] or 0)) <= high and r["file_id"] not in SEEN)
    # a draw after these four leaves out their models: the pool has some 8,000, so two thirds of a further draw would be used ones
    used = set()
    if seed not in (x for x, _ in DRAWN):
        for x, n in DRAWN:
            q = list(ids); random.Random(x).shuffle(q); used.update(q[:n])
    ids = [x for x in ids if x not in used]
    random.Random(seed).shuffle(ids)
    return ids[:count], len(ids)


def run(a):
    with tempfile.TemporaryDirectory() as tmp:
        ids, pool = draw(a.seed, a.count, a.min_faces, a.max_faces, tmp)
        ids = ids[:len(ids) // 2 * 2]                         # two models at a time: each is the other's partner, so a pair never spans both halves
        jobs = [(i // 2, m, ids[i ^ 1], a.tight_every > 0 and i // 2 % a.tight_every == 0) for i, m in enumerate(ids) if i // 2 % a.shards == a.shard]
        print("draw: seed %d, %d of %d models, %d in this shard" % (a.seed, len(ids), pool, len(jobs)))
        out = open(a.out, "w")

        def model(m, other, tight, sink):
            d = os.path.join(tmp, "m"); os.makedirs(d, exist_ok=True); t0 = time.time(); rows = []; end = "ok"
            if all(fetch(BASE + "raw_meshes/%s.stl" % x, os.path.join(d, x + ".stl")) for x in (m, other)):
                try:
                    r = subprocess.run(["dotnet", a.dll, "collect", "--thingi-dir", d, "--id", m, "--with", other] + (["--tight"] if tight else []),
                                       capture_output=True, text=True, timeout=a.timeout)
                    text = r.stdout; end = "ok" if r.returncode == 0 else "exit %d" % r.returncode
                except subprocess.TimeoutExpired as e:
                    text = (e.stdout or b"").decode() if isinstance(e.stdout, (bytes, type(None))) else e.stdout; end = "timeout"
                rows = [l[4:] for l in text.splitlines() if l.startswith("ROW ")]
            else:
                end = "not loaded"
            for f in os.listdir(d):
                os.remove(os.path.join(d, f))
            sink(rows, end, time.time() - t0)
            return rows

        if a.shard == 0:
            for m, other, want in CANARY:
                got = {}
                model(m, other, False, lambda rows, end, s: got.update((r.split("\t")[0].split("_", 1)[1], r.split("\t")[3]) for r in rows))
                bad = {k: (v, got.get(k)) for k, v in want.items() if got.get(k) != v}
                print("canary %s: %s" % (m, "as expected" if not bad else "WRONG %s" % bad))
                if bad:
                    sys.exit(3)
        for n, (i, m, other, tight) in enumerate(jobs):
            def sink(rows, end, sec):
                for r in rows:
                    out.write(r + "\n")
                out.write("#model\t%s\t%d\t%s\t%.0f\t%d\t%d\n" % (m, int(tight), end, sec, len(rows), i)); out.flush()
            model(m, other, tight, sink)
            if n % 10 == 9:
                print("%d of %d models done" % (n + 1, len(jobs)), flush=True)


def split(a):
    rows, models = [], []
    for p in a.rows:
        for l in open(p):
            f = l.rstrip("\n").split("\t")
            (models if f[0] == "#model" else rows).append(f)
    rows = [dict(zip(COLS, f)) for f in rows]; unit = {m[1]: int(m[6]) for m in models}
    print("models %d (%s); runner time in the booleans %.0f min" % (len(models), ", ".join("%s %d" % kv for kv in collections.Counter(m[3] for m in models).most_common()), sum(float(m[4]) for m in models) / 60))
    os.makedirs(a.out, exist_ok=True)
    for group in ("default", "tight"):
        R = [r for r in rows if ("_tight" in r["id"]) == (group == "tight")]
        L = [r for r in R if r["state"] == "leftover"]
        by = collections.defaultdict(list)
        for r in L:
            by[r["id"].split("_")[0]].append(r)
        print("\n%s bound: booleans %d on %d models; clean %d, marked without a defect %d, leftover %d on %d models, no result %d" % (
            group, len(R), len({r["id"].split("_")[0] for r in R}), *(sum(r["state"] == s for r in R) for s in ("clean", "marked", "leftover")), len(by), sum(r["state"] == "none" for r in R)))
        for fam in ("thingi_self", "thingi_rot", "thingi_pair"):
            F = [r for r in R if r["family"] == fam]
            print("  %s: %d booleans, %d leftover" % (fam, len(F), sum(r["state"] == "leftover" for r in F)))
        # one leftover per model first, then second ones; a model and its partner go to one half
        rng = random.Random(a.seed); ms = sorted(by); rng.shuffle(ms)
        for m in ms:
            by[m].sort(key=lambda r: r["id"]); rng.shuffle(by[m])
        us = list(dict.fromkeys(unit[m] for m in ms)); half = {m: ("study", "heldout")[us.index(unit[m]) % 2] for m in ms}
        pick = {"study": [], "heldout": []}
        for depth in range(8):
            for m in ms:
                if depth < len(by[m]) and len(pick[half[m]]) < a.each:
                    pick[half[m]].append(by[m][depth])
        for h, P in pick.items():
            json.dump([{"id": r["id"], "split": h, "source": "real", "family": r["family"], "params": r["params"]} for r in P],
                      open(os.path.join(a.out, "%s_%s.json" % (h, group)), "w"), indent=0)
        print("  study %d on %d models, held out %d on %d models" % tuple(x for h in ("study", "heldout") for x in (len(pick[h]), len({r["id"].split("_")[0] for r in pick[h]}))))
        for r in pick["study"]:
            print("  STUDY " + " ".join("%s=%s" % (c, r[c]) for c in COLS if c != "family" and c != "state" and c != "note"))


def confirm(a):
    """A fresh set for a second run: one leftover each of models that are in none of the sets so far (nor their partners). Only counted, never printed."""
    rows, unit = [], {}
    for p in a.rows:
        for l in open(p):
            f = l.rstrip("\n").split("\t")
            if f[0] == "#model":
                unit[f[1]] = int(f[6])
            else:
                rows.append(dict(zip(COLS, f)))
    used = {unit[x] for p in a.exclude for r in json.load(open(p)) for x in r["params"].split(":")[0].split(",") if x in unit}; by = collections.defaultdict(list)
    for r in rows:
        if r["state"] == "leftover" and "_tight" not in r["id"] and unit[r["id"].split("_")[0]] not in used:
            by[r["id"].split("_")[0]].append(r)
    rng = random.Random(a.seed); ms = sorted(by); rng.shuffle(ms); left = len(ms); P = []; seen = set()
    for m in ms:
        if len(P) < a.each and unit[m] not in seen:
            seen.add(unit[m]); P.append(rng.choice(sorted(by[m], key=lambda r: r["id"])))
    json.dump([{"id": r["id"], "split": "confirm", "source": "real", "family": r["family"], "params": r["params"]} for r in P], open(a.out, "w"), indent=0)
    print("fresh models with a leftover %d, drawn %d; ids by hash only: %s" % (left, len(P), hashlib.sha256(" ".join(r["id"] for r in P).encode()).hexdigest()[:16]))


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("--dll", required=True); r.add_argument("--seed", type=int, required=True); r.add_argument("--count", type=int, required=True)
    r.add_argument("--shard", type=int, default=0); r.add_argument("--shards", type=int, default=1); r.add_argument("--tight-every", type=int, default=4)
    r.add_argument("--min-faces", type=int, default=100); r.add_argument("--max-faces", type=int, default=50000); r.add_argument("--timeout", type=float, default=400); r.add_argument("--out", required=True)
    s = sub.add_parser("split"); s.add_argument("--seed", type=int, required=True); s.add_argument("--each", type=int, default=15); s.add_argument("--out", required=True); s.add_argument("rows", nargs="+")
    c = sub.add_parser("confirm"); c.add_argument("--seed", type=int, required=True); c.add_argument("--each", type=int, default=30); c.add_argument("--out", required=True)
    c.add_argument("--exclude", nargs="+", required=True); c.add_argument("--rows", nargs="+", required=True)
    a = ap.parse_args(); {"run": run, "split": split, "confirm": confirm}[a.cmd](a)


if __name__ == "__main__":
    main()
