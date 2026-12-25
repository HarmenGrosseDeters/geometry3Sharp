# The abc-pairs data class: pairwise booleans (union, intersection, difference) on models of the ABC dataset (Koch et al., CVPR 2019)
# (README.md, "Pairwise booleans on ABC models"). The models are those of abc-chained: the same seeded selection from one chunk, welded,
# snapped to single precision and filtered by data/abc_chained.py (select, prepare). No model, mesh or derived mesh is part of the
# repository: the workflow `.github/workflows/abc-pairs.yml` downloads the chunk on GitHub-hosted runners, and only result rows and model
# ids leave a job. The pairs come in three classes, each run by compare.py as a black box per method with the oracle of thingi-pairs:
#   abc-pairs-generic  the EMBER placement of thingi-pairs: both models normalized to the unit box, B rotated uniformly at random
#                      (Shoemake) and translated uniformly in [-0.5, 0.5]^3 (compare.py case "thingi_pair")
#   abc-pairs-contact  the exact contact placements of thingi-contact (face contact, partial overlap, ulp shift, a few ulps, mirror;
#                      the last three against a copy of A) (compare.py case "thingi_contact")
#   abc-pairs-self     A against a copy of itself rotated about the centre of its bounding box by a small angle (log-uniform in
#                      [SELF_ANGLE]) about a uniformly random axis, no translation: nearly coincident surfaces everywhere
#
#   python3 data/abc_pairs.py generate <clean.csv> <out.csv> [--generic N] [--contact N] [--self N]   the pair list (no meshes)
#   python3 data/abc_pairs.py plan --count N [--shard N] [--only ID,ID]    the job matrix: pairs [lo, hi) of the list per job
#   python3 data/abc_pairs.py manifest <dir> <pairs.csv> <out.jsonl> [--lo N] [--hi N]   the compare.py cases of rows [lo, hi)
#   python3 data/abc_pairs.py summary results.jsonl...      per class (and contact placement) and method
#   python3 data/abc_pairs.py rows results.jsonl...         the rows, one compact line each, for the job log
#
# Everything but `summary` and `rows` is a pure function of its input files and the seeds (SplitMix64 of thingi_pairs.py); the
# list of one count is a prefix of the list of a larger count, per class.
import csv, glob, json, math, os, re, sys
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import thingi_pairs as tp   # noqa: E402
import thingi_contact as tc   # noqa: E402
import abc_chained as ac   # noqa: E402

SEED = 20261208                     # the day of the owner's decision
CLASSES = {"generic": "abc-pairs-generic", "contact": "abc-pairs-contact", "self": "abc-pairs-self"}
COUNTS = {"generic": 300, "contact": 200, "self": 100}
SELF_ANGLE = (1e-6, 0.2)            # radians, log-uniform: from a motion of about 5e-7 at the rim of the unit box (some 1e9 ulps there) to a clear rotation
HEADER = ["pair", "kind", "a", "b", "variant", "axis", "sign", "param", "qx", "qy", "qz", "qw", "tx", "ty", "tz"]
OPS = ["union", "intersection", "difference"]

# --- generate

def random_rotation(rng):
    """a uniformly random unit quaternion (Shoemake), as thingi_pairs.pair_rows"""
    u1, u2, u3 = rng.uniform(), rng.uniform(), rng.uniform()
    s1, s2 = math.sqrt(1 - u1), math.sqrt(u1)
    return (s1 * math.sin(2 * math.pi * u2), s1 * math.cos(2 * math.pi * u2), s2 * math.sin(2 * math.pi * u3), s2 * math.cos(2 * math.pi * u3))

def small_rotation(rng):
    """a rotation by an angle log-uniform in SELF_ANGLE about a uniformly random axis"""
    lo, hi = SELF_ANGLE
    angle = math.exp(math.log(lo) + rng.uniform() * (math.log(hi) - math.log(lo)))
    z = 2 * rng.uniform() - 1
    phi = 2 * math.pi * rng.uniform()
    r = math.sqrt(max(0.0, 1 - z * z))
    s = math.sin(angle / 2)
    return (r * math.cos(phi) * s, r * math.sin(phi) * s, z * s, math.cos(angle / 2))

def other(models, rng, a):
    b = a
    while b == a:
        b = models[rng.below(len(models))]
    return b

def kind_rows(models, kind, count, seed=SEED):
    """count rows of a class, each from its own stream (seed + 7919 x class index), so that a prefix stays a prefix"""
    rng = tp.SplitMix64(seed + 7919 * list(CLASSES).index(kind))
    rows = []
    blank = [""] * 4
    for i in range(count):
        a = models[rng.below(len(models))]
        if kind == "generic":
            b = other(models, rng, a)
            q = random_rotation(rng)
            t = tuple(rng.uniform() - 0.5 for _ in range(3))
            rows.append([f"g{i:04d}", kind, a, b] + blank + [f"{x:.12f}" for x in q + t])
        elif kind == "contact":
            variant = tc.VARIANTS[rng.below(len(tc.VARIANTS))]
            b = a if variant in tc.SAME_MODEL else other(models, rng, a)
            axis, sign, param = rng.below(3), 1 if rng.below(2) == 0 else -1, rng.below(tc.PARAMS[variant])
            rows.append([f"c{i:04d}", kind, a, b, variant, axis, sign, param] + [""] * 7)
        else:
            q = small_rotation(rng)
            rows.append([f"s{i:04d}", kind, a, a] + blank + [f"{x:.17g}" for x in q] + ["0", "0", "0"])
    return rows

def generate(clean, out, counts=None):
    counts = dict(COUNTS, **(counts or {}))
    lo, hi = ac.CLEAN_TRIS
    pool = sorted(k for k, n in clean if lo <= n <= hi)
    if len(pool) < 2:
        raise SystemExit(f"only {len(pool)} clean models with {lo}-{hi} triangles")
    rows = [r for k in CLASSES for r in kind_rows(pool, k, counts[k])]
    with open(out, "w", newline="") as f:
        f.write(f"# abc-pairs: {', '.join(f'{counts[k]} {k}' for k in CLASSES)}; SplitMix64 seed {SEED} (+7919 x class index), "
                f"from {len(pool)} clean models with {lo}-{hi} triangles\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(HEADER)
        w.writerows(rows)
    return rows

def read_pairs(path):
    with open(path) as f:
        return list(csv.DictReader(l for l in f if not l.startswith("#")))

# --- plan and manifest

def plan(count, shard=75, only=""):
    """the job matrix: job i runs the rows [lo, hi) of the list (the list's length is fixed by the counts, before any model is read)"""
    if shard < 1:
        raise ValueError("a shard needs at least one pair")
    include = [{"id": f"pairs-{i}", "lo": lo, "hi": min(lo + shard, count)} for i, lo in enumerate(range(0, count, shard))]
    wanted = {x for x in only.split(",") if x}
    if wanted:
        missing = wanted - {j["id"] for j in include}
        if missing:
            raise ValueError(f"no such job: {', '.join(sorted(missing))}")
        include = [j for j in include if j["id"] in wanted]
    return {"include": include}

def missing_jobs(matrix, art):
    """the ids of the planned jobs that left no result rows under art (a failed download, a lost artifact). Searched by file name:
    the artifact folder is pairs-<id>, and a single artifact may land in art itself"""
    return [j["id"] for j in matrix["include"] if not glob.glob(os.path.join(art, "**", f"results-{j['id']}.jsonl"), recursive=True)]

def case(d, r):
    """the compare.py case of a row"""
    cls = CLASSES[r["kind"]]
    a, b = ac.mesh_file(d, r["a"]), ac.mesh_file(d, r["b"])
    name = f"{r['pair']}_{r['a']}+{r['b']}" if r["kind"] != "contact" else f"{r['pair']}_{r['variant']}_{r['a']}+{r['b']}"
    if r["kind"] == "contact":
        return {"class": cls, "name": name, "thingi_contact": [a, b, r["variant"], r["axis"], r["sign"], r["param"]]}
    return {"class": cls, "name": name, "thingi_pair": [a, b] + [r[k] for k in HEADER[8:]]}

def cmd_manifest(d, pairs, out, lo=0, hi=None):
    rows = read_pairs(pairs)[lo:hi]
    with open(out, "w") as f:
        for r in rows:
            f.write(json.dumps(case(d, r)) + "\n")
    print(len(rows), "cases ->", out)
    return rows

# --- summary

def load(files):
    """the last row per (case, method) of the result files (compare.py --resume may append a case again); export rows (a placement
    refused or a model that did not load) apart"""
    last, refused = {}, {}
    for f in files:
        with open(f) as fh:
            for l in fh:
                if not l.strip():
                    continue
                try:
                    r = json.loads(l)
                except ValueError:
                    continue
                if not str(r.get("class", "")).startswith("abc-pairs"):
                    continue
                if r.get("method") == "export":
                    refused[(r["class"], r["file"])] = r.get("error", "")
                else:
                    last[(r["class"], r["file"], r["method"])] = r
    return last, refused

def group(r):
    """the line of the summary: the class, and for the contact class its placement"""
    if r["class"] == CLASSES["contact"]:
        variant = r["file"].split("_")[1]
        return f"{r['class']} {variant}"
    return r["class"]

def removed(r, op):
    """components that the rounding stage of ours removed from the result of op (None: not recorded, or another method)"""
    return r.get(f"{op}_removed_components")

def cmd_summary(files, out=sys.stdout):
    last, refused = load(files)
    by = {}
    for r in last.values():
        by.setdefault((group(r), r["method"]), []).append(r)
    p = lambda s: print(s, file=out)
    p("| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding "
      "| unclean | max volume error | median ms | p95 ms | max ms | removed components |")
    p("|" + "---|" * 16)
    order = lambda g: (list(CLASSES.values()).index(g.split(" ")[0]) if g.split(" ")[0] in CLASSES.values() else 9, g)
    for (g, m), rs in sorted(by.items(), key=lambda kv: (order(kv[0][0]), kv[0][1])):
        n = ok = rej = bad = clean = empty = empty_removed = removed_total = 0
        unclean, errs, ms = {}, [], []
        for r in rs:
            for op in OPS:
                n += 1
                s = r.get(f"{op}_status")
                if s == "rejected":
                    rej += 1
                    continue
                if s != "ok":
                    bad += 1
                    continue
                ok += 1
                ms.append(r.get(f"{op}_ms") or 0)
                reason = r.get(f"{op}_clean_reason")
                if reason is None:
                    reason = "not evaluated"
                if reason == "":
                    clean += 1
                elif reason == "empty" and tp.consistent(r):
                    if removed(r, op):
                        empty_removed += 1
                    else:
                        empty += 1
                elif reason == "empty":
                    unclean["empty (inconsistent)"] = unclean.get("empty (inconsistent)", 0) + 1
                else:
                    unclean[reason] = unclean.get(reason, 0) + 1
            removed_total += sum(removed(r, op) or 0 for op in OPS)
            errs += [r[k] for k in ("ie_error", "diff_error", "expected_error") if r.get(k) is not None]
        ms.sort()
        p95 = ms[min(len(ms) - 1, int(0.95 * len(ms)))] if ms else float("nan")
        p(f"| {g} | {m} | {len(rs)} | {n} | {ok} | {rej} | {bad} | {clean} | {empty} | {empty_removed} | "
          f"{', '.join(f'{k} {v}' for k, v in sorted(unclean.items())) or '–'} | {max(errs, default=float('nan')):.2e} | "
          f"{st.median(ms) if ms else float('nan'):.0f} | {p95:.0f} | {max(ms, default=float('nan')):.0f} | {removed_total if m == 'ours' else '–'} |")
    if refused:
        p("")
        p(f"Placements refused or models not loaded (no method ran): {len(refused)}")
        reasons = {}
        for (cls, _), e in refused.items():
            m = re.match(r"^\w+\(['\"](.*)", e)
            key = (cls, (m.group(1) if m else e).split(":")[0][:60])
            reasons[key] = reasons.get(key, 0) + 1
        for (cls, e), k in sorted(reasons.items()):
            p(f"- {cls}: {e} ({k})")

ROW_KEYS = ["class", "file", "method", "ie_error", "diff_error", "expected_error"] + \
    [f"{op}_{k}" for op in OPS for k in ("status", "clean_reason", "ms", "tris", "removed_components")]

def cmd_rows(files, out=sys.stdout):
    """the rows as compact lines `ABCPAIR {json}` with the fields of the summary: the job log keeps them where an artifact cannot be fetched"""
    last, refused = load(files)
    for r in last.values():
        print("ABCPAIR " + json.dumps({k: r[k] for k in ROW_KEYS if k in r}, separators=(",", ":")), file=out)
    for (cls, f), e in refused.items():
        print("ABCPAIR " + json.dumps({"class": cls, "file": f, "method": "export", "error": e[:200]}, separators=(",", ":")), file=out)

def main(a):
    def opt(name, default, conv=str):
        return conv(a[a.index(name) + 1]) if name in a else default
    if a[:1] == ["generate"]:
        counts = {k: opt(f"--{k}", COUNTS[k], int) for k in CLASSES}
        generate(ac.read_clean(a[1]), a[2], counts)
    elif a[:1] == ["plan"]:
        print(json.dumps(plan(opt("--count", sum(COUNTS.values()), int), opt("--shard", 75, int), opt("--only", ""))))
    elif a[:1] == ["manifest"]:
        cmd_manifest(a[1], a[2], a[3], opt("--lo", 0, int), opt("--hi", None, int))
    elif a[:1] == ["missing"]:
        print(",".join(missing_jobs(json.loads(a[2]), a[1])))
    elif a[:1] == ["summary"]:
        cmd_summary(a[1:])
    elif a[:1] == ["rows"]:
        cmd_rows(a[1:])
    else:
        sys.exit(__doc__ or "usage: see the header of data/abc_pairs.py")

if __name__ == "__main__":
    main(sys.argv[1:])
