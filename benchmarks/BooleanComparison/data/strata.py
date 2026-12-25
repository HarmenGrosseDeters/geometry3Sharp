# The strata of the stratified boolean benchmark (docs/internal/design/BOOLEAN_BENCHMARK_STRATIFICATION.md) and its report.
#
#   python3 data/strata.py tag <results.jsonl>... [--features <pair_features.jsonl>] > tagged.jsonl
#       one line per (case, method) row: class, file, method and the stratum of each of the eight axes
#   python3 data/strata.py report <results.jsonl>... [--features <pair_features.jsonl>] [--models <model_features.csv>,...] [--timeout S]
#                             [--min-n N] [--ref METHOD] [--methods m1,m2]
#       the coverage header, then per axis, stratum and method the outcome tiers and the timing on the shared subset
#   python3 data/strata.py features <cases.jsonl> <out.jsonl>
#       the pair features of compare.py cases without a boolean: each case is placed as compare.py places it and measured
#       (BooleanComparison pair-features); one line {class, file, features} per case; resumes (cases in <out> are skipped)
#
# The features of a row are, in this order: the row's own (input.features, written by compare.py since the features were added),
# a line of --features with the row's class and file (the hosted feature job for rows of earlier runs), or what the row itself says
# (sizes, input cleanliness, the class and its placement). An axis that none of them decides is "unknown" and is listed in the
# coverage header, never guessed.
import csv, json, math, os, shutil, sys, tempfile
import statistics as st

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

OPS = ["union", "intersection", "difference"]
ROW_OPS = OPS + ["final"]        # ("final": the last result of a sequence, the rows of the procedural chains)
TOL = 1e-7                      # the volume identity tolerance of the thingi-pairs classes (thingi_pairs.TOL)

AXES = {
    "scale": ["small", "medium", "large", "asymmetric"],
    "validity": ["clean-manifold", "multi-component", "self-intersecting", "open-far", "open-crossed", "non-manifold-degenerate"],
    "contact": ["generic-transverse", "exact-coplanar", "exact-touch-pinch", "near-coincident", "disjoint-contained"],
    "density": ["sparse", "moderate", "dense-local", "face-amplified"],
    "combinatorial": ["normal", "high-valence-hub", "large-planar-patch"],
    "rounding": ["well-shaped", "sliver-rich", "micro-cluster-prone"],
    "coordinates": ["unit-origin", "far-from-origin", "scale-mismatch", "full-mantissa"],
    "operation": ["binary", "short-chain", "deep-chain", "n-ary"],
}
# the thresholds of the plan (owner-approved 2026-12-08), with the owner decisions of 2026-12-09: slivers inside the overlap box only,
# full mantissa of the models before the placement, face amplification on the p99 of the candidates per triangle, the planar patch
# relative to the overlap's triangles (PLANAR_SHARE of them, and more than PLANAR_PATCH); the design note gives the reasons
SMALL, MEDIUM, ASYMMETRIC = 10_000, 100_000, 50
# (face-amplified on the p99 > 1000, coordinator 2026-12-09: 31 of the 1219 measured pairs, about the 30 per stratum of the plan; at 100 it held 42 %)
SPARSE_FRACTION, SPARSE_MEAN, DENSE_MEAN, DENSE_MAX, AMPLIFIED_MAX = 0.01, 2, 8, 50, 1000
HUB, PLANAR_PATCH, PLANAR_SHARE = 256, 100, 0.2
# (sliver-rich on the p99 aspect inside the overlap alone, coordinator 2026-12-09: the smallest angle, one triangle, put 72 % of the pairs there)
SLIVER_ASPECT, CLUSTER_CELL = 1e3, 16
FAR, SCALE_MISMATCH, FULL_MANTISSA = 1e3, 1e3, 0.5
# the placements of thingi-contact / abc-pairs-contact and what they make
PLACEMENT_CONTACT = {"face-contact": "exact-coplanar", "partial-overlap": "exact-coplanar", "mirror": "exact-coplanar",
                     "ulp-shift": "near-coincident", "ulp-shift-few": "near-coincident"}
CHAIN_CLASSES = {"abc-chained": "short-chain", "abc-chained-exact": "short-chain",
                 # the procedural chains (strata_families.py, StrataFamilies.cs): the depth is in the class; 3-5 steps are short, >= 20 deep
                 "strata-proc-chain-5": "short-chain", "strata-proc-chain-25": "deep-chain", "strata-proc-chain-100": "deep-chain"}

def placement(row):
    """the contact placement of a row of a contact class (thingi-contact: <variant>_pNNNN_...; abc-pairs-contact: cNNNN_<variant>_...)"""
    cls, f = row.get("class", ""), row.get("file", "")
    if cls == "thingi-contact":
        return f.split("_p")[0]
    if cls == "abc-pairs-contact":
        parts = f.split("_")
        return parts[1] if len(parts) > 2 else None
    return None

def features_of(row, table):
    """the row's own features, with the keys it lacks taken from the feature table (a row measured before a feature was added gets
    it from a later table run); the table alone where the row has none"""
    t = table.get((row.get("class"), row.get("file")))
    f = (row.get("input") or {}).get("features")
    if isinstance(f, dict) and "error" not in f:
        if isinstance(t, dict) and "error" not in t:
            merged = dict(t)
            merged.update(f)
            return merged
        return f
    return t

def model_ids(row):
    """the ids of the two models of a row (input.a / input.b, else the "<a>+<b>" end of its file name)"""
    inp = row.get("input") or {}
    if inp.get("a") and inp.get("b"):
        return inp["a"], inp["b"]
    tail = row.get("file", "").split("_")[-1]
    return tuple(tail.split("+", 1)) if "+" in tail else (None, None)

def strata(row, table=None, models=None):
    """the stratum of each axis of a row ("unknown" where neither features nor the row decide it); models: model id -> model features"""
    table = table or {}
    models = models or {}
    f = features_of(row, table) or {}
    inp = row.get("input") or {}
    s = {}
    # 1 scale & asymmetry
    ta, tb = f.get("tris_a", inp.get("trisA")), f.get("tris_b", inp.get("trisB"))
    if ta is not None and tb is not None:
        ratio = max(ta, tb) / max(1, min(ta, tb))
        s["scale"] = "asymmetric" if ratio >= ASYMMETRIC else "small" if ta + tb < SMALL else "medium" if ta + tb < MEDIUM else "large"
    else:
        s["scale"] = "unknown"
    # 2 input validity & topology
    if f:
        reasons = (f.get("reason_a") or "", f.get("reason_b") or "")
        if any("self-intersections" in r for r in reasons):
            s["validity"] = "self-intersecting"
        elif f.get("boundary_edges", 0) > 0 or any(r == "not closed" for r in reasons):
            s["validity"] = "open-crossed" if f.get("boundary_vertices_overlap", 0) > 0 else "open-far"
        elif any(r for r in reasons):
            s["validity"] = "non-manifold-degenerate"
        elif max(f.get("components_a", 1), f.get("components_b", 1)) > 1:
            s["validity"] = "multi-component"
        else:
            s["validity"] = "clean-manifold"
    else:
        s["validity"] = "unknown"          # (a clean input list does not exclude several components: only the features decide)
    # 3 contact & coplanarity: the placement where it is known, else the features
    p = placement(row)
    if p in PLACEMENT_CONTACT:
        s["contact"] = PLACEMENT_CONTACT[p]
    elif f:
        if not f.get("boxes_overlap", True) or f.get("candidate_pairs", 0) == 0:
            s["contact"] = "disjoint-contained"
        elif f.get("coplanar_pairs", 0) > 0:
            s["contact"] = "exact-coplanar"
        elif f.get("near_coincident_pairs", 0) > 0:
            s["contact"] = "near-coincident"
        else:
            s["contact"] = "generic-transverse"
    else:
        s["contact"] = "unknown"
    # 4 intersection density
    if f:
        mean, mx, frac = f.get("candidates_per_tri_mean", 0), f.get("candidates_per_tri_max", 0), f.get("overlap_fraction", 0)
        p99 = f.get("candidates_per_tri_p99")
        if p99 is None:
            s["density"] = "unknown"          # (face amplification is decided on the p99, which rows measured before 2026-12-09 lack)
        else:
            s["density"] = ("face-amplified" if p99 > AMPLIFIED_MAX else "dense-local" if mean > DENSE_MEAN or mx > DENSE_MAX
                            else "sparse" if frac < SPARSE_FRACTION and mean < SPARSE_MEAN else "moderate")
        # 5 combinatorial extremes: the largest coplanar patch relative to the triangles in the overlap
        overlap_tris = f.get("overlap_tris")
        if overlap_tris is None:                # (rows measured before 2026-12-09: the share of the overlap times the sizes)
            overlap_tris = frac * (f.get("tris_a", 0) + f.get("tris_b", 0))
        patch = f.get("largest_coplanar_patch_overlap", 0)
        s["combinatorial"] = ("high-valence-hub" if f.get("max_valence_overlap", 0) >= HUB
                              else "large-planar-patch" if patch > PLANAR_PATCH and patch >= PLANAR_SHARE * overlap_tris else "normal")
        # 6 rounding / cluster stress: the slivers inside the overlap box
        if f.get("max_cluster_cell_overlap", 0) >= CLUSTER_CELL:
            s["rounding"] = "micro-cluster-prone"
        elif f.get("aspect_p99_overlap") is None:
            s["rounding"] = "unknown"
        else:
            s["rounding"] = "sliver-rich" if f["aspect_p99_overlap"] > SLIVER_ASPECT else "well-shaped"
        # 7 coordinates: the placement (far, scale mismatch), then the precision of the models before it
        if f.get("center_over_diag", 0) > FAR:
            s["coordinates"] = "far-from-origin"
        elif f.get("diag_ratio", 1) >= SCALE_MISMATCH:
            s["coordinates"] = "scale-mismatch"
        else:
            ma, mb = (models.get(i) for i in model_ids(row))
            if ma is None or mb is None:
                s["coordinates"] = "unknown"
            else:
                s["coordinates"] = "full-mantissa" if max(ma.get("full_mantissa", 0), mb.get("full_mantissa", 0)) > FULL_MANTISSA else "unit-origin"
    else:
        for a in ("density", "combinatorial", "rounding", "coordinates"):
            s[a] = "unknown"
    # 8 operation structure: the class
    cls = row.get("class", "")
    s["operation"] = CHAIN_CLASSES.get(cls, "n-ary" if cls.startswith(("nary", "strata-proc-nary-")) else "binary")
    return s

# --- outcomes

def tier(row, op):
    """the outcome of one operation: rejected (the method refused the input), failed (failed / crash / timeout), clean (including an
    empty result that is volume-consistent, and a pinched one: correct, touching itself only at an edge or a vertex, which the eval
    splits; analyze.py, owner 2026-11-17; the report counts them), degenerate-only (closed, no self-intersection, identities hold, only degenerate triangles:
    a report column, NotCleanReason is unchanged), emptied (empty because the rounding removed components: the thin-solid rule,
    owner 2026-11-19; its own tier, owner 2026-12-09), broken (anything else)"""
    s = row.get(f"{op}_status")
    if s == "rejected":
        return "rejected"
    if s != "ok":
        return "failed"
    reason = row.get(f"{op}_clean_reason")
    if op == "final" and reason is None:
        # (a sequence is evaluated without NotCleanReason: its last result is clean when it is closed, manifold, free of self-intersections,
        # degenerate and zero-area triangles and unpaired edges, and has the analytic volume; a pinch (touching itself at an edge or a vertex)
        # is correct and stays clean, as in the binary rows, owner 2026-11-17)
        bad = (not row.get("final_wclosed") or not row.get("final_manifold_closed") or row.get("final_selfint") or row.get("final_degenerate")
               or row.get("final_zero_area") or row.get("final_unpaired_edges"))
        return "broken" if bad or (row.get("expected_error") or 0) > TOL else "clean"
    consistent = all((row.get(k) or 0) <= TOL for k in ("ie_error", "diff_error"))
    if reason == "":
        return "clean"
    if reason == "empty" and consistent and not row.get(f"{op}_removed_components"):
        return "clean"
    if reason == "empty" and row.get(f"{op}_removed_components"):
        # (owner 2026-12-09: a result the thin-solid rule emptied is its own tier, neither clean nor broken)
        return "emptied"
    if reason == "pinches" and consistent:
        return "clean"
    if reason == "degenerate triangles" and consistent and not row.get(f"{op}_selfint") and row.get(f"{op}_manifold_closed", True):
        return "degenerate-only"
    return "broken"

def wilson(k, n, z=1.96):
    """the Wilson score interval of k successes in n trials"""
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))

def shifted_geomean(xs, shift=10.0):
    """the shifted geometric mean (shift 10 ms) of times in ms"""
    if not xs:
        return float("nan")
    return math.exp(sum(math.log(x + shift) for x in xs) / len(xs)) - shift

def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")

# --- loading

def load(files):
    last = {}
    for path in files:
        with open(path) as f:
            for l in f:
                if not l.strip():
                    continue
                try:
                    r = json.loads(l)
                except ValueError:
                    continue
                if r.get("method") in (None, "export") or "file" not in r:
                    continue
                key = (r.get("class"), r["file"], r["method"], r.get("step"))
                last[key] = r
    return list(last.values())

def load_table(path):
    table = {}
    if path:
        with open(path) as f:
            for l in f:
                if l.strip():
                    r = json.loads(l)
                    table[(r["class"], r["file"])] = r.get("features") or r
    return table

# --- report

def load_models(paths):
    """model id -> its row of a model_features.csv (several files, comma-separated; the first row of an id wins)"""
    models = {}
    for path in [x for x in (paths or "").split(",") if x]:
        with open(path) as f:
            for r in csv.DictReader(f):
                if r.get("id") and r["id"] not in models:
                    models[r["id"]] = {k: (float(v) if k not in ("id", "reason") and v not in ("", None) else v) for k, v in r.items()}
    return models

def report(rows, table=None, timeout=300.0, min_n=30, ref="ours", out=sys.stdout, models=None):
    table = table or {}
    p = lambda s="": print(s, file=out)
    # a case is (class, file, step); its strata come from any of its rows (the features do not depend on the method)
    tags = {}
    for r in rows:
        k = (r.get("class"), r["file"], r.get("step"))
        if k not in tags or "unknown" in tags[k].values():
            tags[k] = strata(r, table, models)
    cases = list(tags)
    methods = sorted({r["method"] for r in rows})
    by = {}
    for r in rows:
        by.setdefault((r.get("class"), r["file"], r.get("step")), {})[r["method"]] = r
    # (A) coverage
    p("### Coverage")
    p()
    p(f"{len(cases)} cases, methods {', '.join(methods)}; strata from the row's features, the feature table or the row itself (\"unknown\": none decides).")
    p()
    p("| axis | populated / strata | cases per stratum | under-sampled (< %d) | empty | unknown |" % min_n)
    p("|---|---|---|---|---|---|")
    for a, names in AXES.items():
        count = {n: 0 for n in names}
        unknown = 0
        for k in cases:
            v = tags[k][a]
            if v == "unknown":
                unknown += 1
            else:
                count[v] = count.get(v, 0) + 1
        populated = [n for n in names if count[n] > 0]
        p(f"| {a} | {len(populated)} / {len(names)} | {', '.join(f'{n} {count[n]}' for n in populated) or '–'} | "
          f"{', '.join(n for n in populated if count[n] < min_n) or '–'} | {', '.join(n for n in names if count[n] == 0) or '–'} | {unknown} |")
    p()
    # 2-way: for every pair of axes, the cells (stratum x stratum) without a case, among the strata that occur on both axes
    axes = list(AXES)
    blind = []
    total = filled = 0
    for i in range(len(axes)):
        for j in range(i + 1, len(axes)):
            a, b = axes[i], axes[j]
            seen = {(tags[k][a], tags[k][b]) for k in cases if tags[k][a] != "unknown" and tags[k][b] != "unknown"}
            for x in AXES[a]:
                for y in AXES[b]:
                    total += 1
                    if (x, y) in seen:
                        filled += 1
                    else:
                        blind.append(f"{a}={x} x {b}={y}")
    p(f"2-way coverage: {filled} of {total} cells have a case ({100 * filled / max(1, total):.0f} %); {len(blind)} blind spots.")
    p()
    # the worst stratum for the reference method
    worst = None
    for a, names in AXES.items():
        for n in names:
            ks = [k for k in cases if tags[k][a] == n and ref in by[k]]
            ops = [tier(by[k][ref], op) for k in ks for op in ROW_OPS if f"{op}_status" in by[k][ref]]
            acc = [t for t in ops if t not in ("rejected", "emptied")]      # (emptied by rule: neither clean nor broken)
            if len(acc) < 3:
                continue
            clean = sum(1 for t in acc if t == "clean") / len(acc)
            broken = sum(1 for t in acc if t in ("broken", "failed")) / len(acc)
            if worst is None or clean < worst[2]:
                worst = (a, n, clean, broken, len(acc))
    if worst:
        p(f"Worst stratum for {ref}: {worst[0]} = {worst[1]}: clean {100 * worst[2]:.1f} %, broken or failed {100 * worst[3]:.1f} % of {worst[4]} operations.")
        p()
    # (B) outcomes per axis, stratum and method
    p("### Outcomes per stratum")
    p()
    p("| axis | stratum | method | cases | operations | rejected | failed | clean | degenerate-only | emptied by rule | broken | clean (95 % Wilson, without the emptied) | max identity error | removed components | effort-limit hits | clean of which pinched |")
    p("|" + "---|" * 16)
    for a, names in AXES.items():
        for n in names + ["unknown"]:
            ks = [k for k in cases if tags[k][a] == n]
            if not ks:
                continue
            for m in methods:
                rs = [by[k][m] for k in ks if m in by[k]]
                if not rs:
                    continue
                t = [tier(r, op) for r in rs for op in ROW_OPS if f"{op}_status" in r]
                if not t:
                    continue
                c = {x: t.count(x) for x in ("rejected", "failed", "clean", "degenerate-only", "emptied", "broken")}
                acc = len(t) - c["rejected"] - c["emptied"]
                lo, hi = wilson(c["clean"], acc)
                err = max((r.get(e) or 0 for r in rs for e in ("ie_error", "diff_error")), default=0)
                removed = sum((r.get(f"{op}_removed_components") or 0) for r in rs for op in ROW_OPS) if m == "ours" else "–"
                effort = sum(1 for r in rs for op in ROW_OPS if ((r.get(f"{op}_rounding") or {}).get("evaluation_limit_reached")
                                                            or (r.get(f"{op}_rounding") or {}).get("stopped_by_pair_tests"))) if m == "ours" else "–"
                pinched = sum(1 for r in rs for op in ROW_OPS if f"{op}_status" in r and r.get(f"{op}_clean_reason") == "pinches" and tier(r, op) == "clean")
                p(f"| {a} | {n} | {m} | {len(rs)} | {len(t)} | {c['rejected']} | {c['failed']} | {c['clean']} | {c['degenerate-only']} | {c['emptied']} | {c['broken']} | "
                  f"{100 * lo:.0f}-{100 * hi:.0f} % | {err:.1e} | {removed} | {effort} | {pinched} |")
    p()
    # (C) timing on the shared subset: the operations every method solved without "broken" (clean or degenerate-only)
    p("### Timing on the shared subset")
    p()
    p(f"Per stratum: operations that all of {', '.join(methods)} solved (clean or degenerate-only). Ratios are per operation, method over {ref}. "
      f"PAR-2 over the whole stratum (an operation not solved counts 2 x {timeout:g} s).")
    p()
    p("| axis | stratum | method | shared / operations | median ms | p90 ms | max ms | > 5 s | > 20 s | shifted geomean ms | ratio median | ratio geomean | ratio p90 | PAR-2 s |")
    p("|" + "---|" * 15)
    for a, names in AXES.items():
        for n in names + ["unknown"]:
            ks = [k for k in cases if tags[k][a] == n and all(m in by[k] for m in methods)]
            if not ks:
                continue
            ops = [(k, op) for k in ks for op in ROW_OPS if all(f"{op}_status" in by[k][m] for m in methods)]
            shared = [(k, op) for k, op in ops if all(tier(by[k][m], op) in ("clean", "degenerate-only") for m in methods)]
            for m in methods:
                ms = [by[k][m].get(f"{op}_ms") or 0 for k, op in shared]
                ratios = [(by[k][m].get(f"{op}_ms") or 0.0) / max(1e-3, by[k][ref].get(f"{op}_ms") or 0.0) for k, op in shared] if ref in methods else []
                par2 = sum(((by[k][m].get(f"{op}_ms") or 0) / 1000 if tier(by[k][m], op) in ("clean", "degenerate-only", "emptied") else 2 * timeout)
                           for k, op in ops) / max(1, len(ops))
                p(f"| {a} | {n} | {m} | {len(shared)} / {len(ops)} | {st.median(ms) if ms else float('nan'):.0f} | {pct(ms, 0.9):.0f} | "
                  f"{max(ms, default=float('nan')):.0f} | {sum(1 for x in ms if x > 5000)} | {sum(1 for x in ms if x > 20000)} | {shifted_geomean(ms):.0f} | "
                  f"{st.median(ratios) if ratios else float('nan'):.2f} | {math.exp(sum(math.log(max(x, 1e-9)) for x in ratios) / len(ratios)) if ratios else float('nan'):.2f} | "
                  f"{pct(ratios, 0.9):.2f} | {par2:.1f} |")
    if blind:
        p()
        p(f"<details><summary>2-way blind spots ({len(blind)})</summary>")
        p()
        for b in blind:
            p(f"- {b}")
        p()
        p("</details>")

def cmd_features(cases_path, out):
    """the pair features of every case of a compare.py manifest (no boolean); refusals are kept as {"error": ...}"""
    import compare
    done = set()
    if os.path.exists(out):
        with open(out) as f:
            for l in f:
                try:
                    r = json.loads(l)
                    done.add((r["class"], r["file"]))
                except (ValueError, KeyError):
                    pass
    with open(cases_path) as f:
        cases = [json.loads(l) for l in f if l.strip()]
    with open(out, "a") as o:
        for c in cases:
            if (c["class"], c["name"]) in done or "sequence" in c:
                continue
            d = tempfile.mkdtemp(prefix="strata_")
            try:
                compare.place(c, d)
                feats = compare.pair_features(d)
            except Exception as ex:
                feats = {"error": repr(ex)[:200]}
            finally:
                shutil.rmtree(d, ignore_errors=True)
            o.write(json.dumps({"class": c["class"], "file": c["name"], "features": feats}) + "\n")
            o.flush()

def main(a):
    def opt(name, default, conv=str):
        return conv(a[a.index(name) + 1]) if name in a else default
    files = [x for i, x in enumerate(a[1:], 1) if not x.startswith("--") and not a[i - 1].startswith("--")]
    if a[:1] == ["features"]:
        cmd_features(files[0], files[1])
        return
    table = load_table(opt("--features", None))
    models = load_models(opt("--models", ""))
    rows = load(files)
    wanted = [m for m in opt("--methods", "").split(",") if m]
    if wanted:
        rows = [r for r in rows if r["method"] in wanted]
    if a[:1] == ["tag"]:
        for r in rows:
            print(json.dumps({"class": r.get("class"), "file": r["file"], "method": r["method"], "step": r.get("step"), **strata(r, table, models)}))
    elif a[:1] == ["report"]:
        report(rows, table, opt("--timeout", 300.0, float), opt("--min-n", 30, int), opt("--ref", "ours"), models=models)
    else:
        sys.exit("usage: see the header of data/strata.py")

if __name__ == "__main__":
    main(sys.argv[1:])
