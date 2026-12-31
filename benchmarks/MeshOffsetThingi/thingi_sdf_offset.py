# MeshOffset (SDF + dual contouring) on Thingi10K (driver of Program.cs). Planning, fetching and running are those of
# ../MeshMiteredOffsetThingi/thingi_offset.py (the same seeded model order, so a plan with the same count, max-tris, fractions and modes holds the
# same cases as a MeshMiteredOffset run); only the tool and the summary differ. Nothing of the data is committed; the rows hold ids, sizes, verdicts and times.
#
#   python3 thingi_sdf_offset.py plan|fetch|run ...      as thingi_offset.py (run: --tool defaults to MeshOffsetThingi.dll)
#   python3 thingi_sdf_offset.py summary <rows.jsonl|job.log>... [--mitered <rows.jsonl|job.log>...]
#           rates by mode and fraction, defect/refusal classes, the pre-repair column, Hausdorff to the mitered result, one row per
#           non-ok case; with --mitered, a cross table of the verdicts against the MeshMiteredOffsetThingi rows of the same cases
import os, re, sys
from collections import Counter, defaultdict
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "MeshMiteredOffsetThingi"))      # (also under python3 -I)
import thingi_offset as base

OK = ("ok", "empty")
BROKEN = ("error", "load-failed", "timeout", "process failed")

def pct(a, q):
    return base.pct(a, q)

def cls(r):
    v = r["verdict"]
    if v == "defect":
        return f"defect / {r.get('defects', '')}"
    if v == "refused-input":
        return f"refused-input / {r.get('status', '-')} / repaired: {r.get('rep_verdict', '-')}" + (f" {r.get('rep_status', '')}" if r.get("rep_verdict") == "refused" else "")
    if v == "refused":
        return f"refused / {r.get('status', '-')}"
    return f"{v} / {r.get('error', '')[:60]}" if r.get("error") else v

def mitered_class(r):
    v = r["verdict"]
    return "ok" if v in OK else ("timeout" if v == "timeout" else "wrong" if v in base.WRONG else "refused" if v in base.REFUSED else "broken")

def summary(paths, mitered=()):
    rs, seen = [], set()
    for r in base.load_rows(paths):
        if r["case"] not in seen:
            seen.add(r["case"]); rs.append(r)
    print(f"## MeshOffset (SDF + dual contouring) on Thingi10K ({len(rs)} cases, {len({r['id'] for r in rs})} models)\n")
    print("A case is a model, a mode and a distance (a fraction of the bounding box diagonal). `ok` = Success, closed, finite, clean "
          "(no degenerate triangle; `NotCleanReason` skips its self-intersection pass above 1M tris, logged as `not_clean_check=skipped_size`), SelfIntersectionFree and BandCertified; `defect` = Success with one of these not met; `refused-input` = InvalidInput / NotClosed / "
          "InsideOut (the documented refusals); `refused` = another status (Failed, GridTooLarge, NotResolved, ...); `broken` = exception, load failure, timeout. "
          "Rates are over the cases that are not `empty`.\n")
    print("| mode | fraction | cases | ok | empty | defect | refused-input | refused | broken | ok % | defect % | refused-input % | refused % | broken % | median ms | p95 ms | median tris | median band dev / d |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    g = defaultdict(list)
    for r in rs:
        g[(r["mode"], float(r["fraction"]))].append(r)
    for (m, f), x in sorted(g.items()):
        c = Counter(r["verdict"] for r in x)
        brk = sum(c[v] for v in BROKEN)
        den = max(1, len(x) - c["empty"])
        ms = [r["ms"] for r in x if r.get("ms") is not None]
        tr = [r["res_tris"] for r in x if r.get("res_tris") is not None]
        bd = [r["band_deviation_over_d"] for r in x if r.get("band_deviation_over_d") is not None]      # (null: not finite)
        ref = c["refused"] + c["repair-failed"]
        p = lambda n: f"{100 * n / den:.1f}"
        print(f"| {m} | {f} | {len(x)} | {c['ok']} | {c['empty']} | {c['defect']} | {c['refused-input']} | {ref} | {brk} | "
              f"{p(c['ok'])} | {p(c['defect'])} | {p(c['refused-input'])} | {p(ref)} | {p(brk)} | {pct(ms, .5):.0f} | {pct(ms, .95):.0f} | {pct(tr, .5):.0f} | {pct(bd, .5):.3f} |")
    print("\n### Census pass-line metrics (#3134; non-refused % incl. broken/wrong, reported, not gated)\n")
    print("| mode | fraction | non-refused % | band-certified % of Success | >= 20 s | max ms | repair-failed |")
    print("|---|---|---|---|---|---|---|")
    for (m, f), x in sorted(g.items()):
        c = Counter(r["verdict"] for r in x)
        non_empty = len(x) - c["empty"]
        if non_empty > 0:
            non_ref = non_empty - c["refused"] - c["refused-input"] - c["repair-failed"]
            non_ref_pct = f"{100 * non_ref / non_empty:.1f}"
        else:
            non_ref_pct = "-"
        succ = [r for r in x if r.get("status") == "Success"]
        cert = sum(1 for r in succ if r.get("band_certified") is True)
        cert_pct = f"{100 * cert / len(succ):.1f}" if succ else "-"
        ms = [r["ms"] for r in x if r.get("ms") is not None]
        slow = sum(1 for r in x if (r.get("ms") or 0) >= 20000 or (r.get("rep_repair_ms") or 0) >= 20000 or r["verdict"] == "timeout")
        max_ms = f"{max(ms):.0f}" if ms else "0"
        print(f"| {m} | {f} | {non_ref_pct} | {cert_pct} | {slow} | {max_ms} | {c['repair-failed']} |")
    unknown = [r for r in rs if r["verdict"] not in OK + BROKEN + ("defect", "refused-input", "refused", "repair-failed")]
    if unknown:
        print(f"\n{len(unknown)} rows with an unknown verdict: {Counter(r['verdict'] for r in unknown)}")
    bad = [r for r in rs if r["verdict"] not in OK]
    slow_rows = [r for r in rs if (r.get("ms") or 0) >= 20000 or (r.get("rep_repair_ms") or 0) >= 20000 or r["verdict"] == "timeout"]
    if slow_rows:
        print("\n### Cases >= 20 s (CLAUDE.md time rule)\n")
        print("| id | tris | mode | fraction | verdict | ms | rep_repair_ms |")
        print("|---|---|---|---|---|---|---|")
        for r in sorted(slow_rows, key=lambda r: -(r.get("ms") or r.get("rep_repair_ms") or (r.get("timeout_s") or 0) * 1000)):
            ms_cell = "" if r.get("ms") is None else r["ms"]
            rep_cell = "" if r.get("rep_repair_ms") is None else r["rep_repair_ms"]
            print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | {r['verdict']} | {ms_cell} | {rep_cell} |")
    print("\n### Classes of the cases that are not ok\n")
    print("| mode | class | cases |")
    print("|---|---|---|")
    for (m, k), n in sorted(Counter((r["mode"], cls(r)) for r in bad).items(), key=lambda t: (t[0][0], -t[1])):
        print(f"| {m} | {k} | {n} |")
    refin = [r for r in rs if r["verdict"] == "refused-input"]
    if refin:
        print(f"\n### Refused inputs, second column: MeshRobustRepair, then MeshOffset ({len(refin)} cases)\n")
        print("| first status | after repair | cases |")
        print("|---|---|---|")
        for (s, v), n in sorted(Counter((r.get("status", "-"), (r.get("rep_verdict", "-") + (" / " + r["rep_status"] if r.get("rep_status") and r.get("rep_verdict") != "ok" else ""))) for r in refin).items(), key=lambda t: -t[1]):
            print(f"| {s} | {v} | {n} |")
    hd = [(r, r["hd_over_d"]) for r in rs if r.get("hd_over_d") is not None]
    refst = Counter(r["ref_status"] for r in rs if "ref_status" in r)
    if refst:
        print("\n### Against MeshMiteredOffset (computed in the same process, 60 s budget, miter limit 4)\n")
        print("The two surfaces differ by design at convex corners (the SDF offset is round, the mitered one has miter points, up to about (miter limit - 1) d "
              "from each other near a sharp corner), so `hd / d` is a comparison, not an error. Certified upper bound of the symmetric Hausdorff distance, over d.\n")
        print("Mitered status of the ok cases: " + ", ".join(f"{k} {n}" for k, n in sorted(refst.items())) + "\n")
        print("| mode | fraction | cases with both | hd / d median | p90 | max | not converged |")
        print("|---|---|---|---|---|---|---|")
        gh = defaultdict(list)
        for r, v in hd:
            gh[(r["mode"], float(r["fraction"]))].append((v, r.get("hd_converged", True)))
        for (m, f), x in sorted(gh.items()):
            v = [a for a, _ in x]
            print(f"| {m} | {f} | {len(x)} | {pct(v, .5):.3f} | {pct(v, .9):.3f} | {max(v):.3f} | {sum(1 for _, c in x if not c)} |")
    if mitered:
        mrs = {r["case"]: r for r in base.load_rows(mitered)}
        both = [(r, mrs[r["case"]]) for r in rs if r["case"] in mrs]
        print(f"\n### Against the MeshMiteredOffsetThingi rows of the same cases ({len(both)} of {len(rs)} cases found)\n")
        print("| mode | fraction | mitered ok | SDF ok there | mitered refused / wrong | SDF ok there | mitered timeout | SDF ok there | SDF ok where mitered is not ok |")
        print("|---|---|---|---|---|---|---|---|---|")
        gm = defaultdict(list)
        for s, mr in both:
            gm[(s["mode"], float(s["fraction"]))].append((s, mr))
        for (m, f), x in sorted(gm.items()):
            def cell(pred):
                sel = [s for s, mr in x if pred(mitered_class(mr))]
                return len(sel), sum(1 for s in sel if s["verdict"] in OK)
            a, ao = cell(lambda c: c == "ok"); b, bo = cell(lambda c: c in ("refused", "wrong")); t, to = cell(lambda c: c == "timeout")
            print(f"| {m} | {f} | {a} | {ao} | {b} | {bo} | {t} | {to} | {bo + to} of {b + t} |")
    print("\n### Cases that are not ok (one row per case: model id, triangles, mode, fraction, class, ms)\n")
    print("| id | tris | mode | fraction | class | ms |")
    print("|---|---|---|---|---|---|")
    for r in sorted(bad, key=lambda r: (int(r["id"]), r["mode"], float(r["fraction"]))):
        print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | {cls(r)} | {r.get('ms', '')} |")
    missing_table(rs)
    print_lfs_summary(rs)
    return 0

LFS_METRICS = (
    ("cell_over_lfs_wall_min", True),
    ("cell_over_lfs_wall_p05", True),
    ("cell_over_lfs_wall_p50", True),
    ("d_over_lfs_wall_p50", True),
    ("d_over_lfs_vol", True),
    ("tol_over_lfs_wall_min", True),
    ("cell_over_lfs_edge_p05", True),
    ("lfs_acute_tip_over_d", True),
    ("lfs_min_comp_diag_over_diag", False),
)

def missing_table(rs):
    """#2623: Successes whose result lacks a part of the offset surface, and what RefineMissingSurface (rm_*) makes of them."""
    succ = [r for r in rs if r.get("status") == "Success" and "surface_complete" in r]
    if not succ:
        return
    print("\n### Missing offset surface (#2623; not complete = a part is missing or not proven to be there)\n")
    print("| mode | fraction | Success | certified | near the offset only (certified before the check) | not complete | part > 0.5 d away | complete with RefineMissingSurface | then part > 0.5 d away | certified then | median time factor | max | peak MB before / then (max) |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    away = {str(r["id"]) for r in rs if (r.get("centre_over_extent") or 0) > 16}
    for m, f in sorted({(r["mode"], r["fraction"]) for r in succ}):
        x = [r for r in succ if (r["mode"], r["fraction"]) == (m, f)]
        bad = [r for r in x if not r["surface_complete"]]
        far = lambda k, rows: sum(1 for r in rows if (r.get(k) or 0) > 0.5)
        t = [r["rm_ms"] / r["ms"] for r in bad if r.get("rm_ms") and r.get("ms")]
        # (a case without a result with the option keeps what it had)
        after = [r["rm_missing_distance_over_d"] if "rm_missing_distance_over_d" in r else r.get("missing_distance_over_d") or 0 for r in bad]
        print(f"| {m} | {f} | {len(x)} | {sum(1 for r in x if r.get('band_certified'))} | {sum(1 for r in x if r.get('uncertified_tris') == 0)} | {len(bad)} | "
              f"{far('missing_distance_over_d', bad)} | {sum(1 for r in bad if r.get('rm_surface_complete'))} | {sum(1 for v in after if v > 0.5)} | "
              f"{sum(1 for r in x if r.get('band_certified') or r.get('rm_band_certified'))} | {pct(t, .5) if t else 0:.1f} | {max(t) if t else 0:.1f} | "
              f"{max((r.get('peak_mb') or 0 for r in bad), default=0):.0f} / {max((r.get('rm_peak_mb') or 0 for r in bad), default=0):.0f} |")
    print(f"\nModels far from the origin (centre beyond 16 extents, computed around the origin): {len(away)}")


def _quantile(xs, q):
    if not xs:
        return None
    s = sorted(xs)
    pos = q * (len(s) - 1)
    i = int(pos)
    f = pos - i
    return s[i] * (1.0 - f) + s[i + 1] * f if i + 1 < len(s) else s[i]

def auroc(pos, neg):
    if not pos or not neg:
        return None
    items = sorted([(float(v), 1) for v in pos] + [(float(v), 0) for v in neg], key=lambda t: t[0])
    rank_sum = 0.0
    i = 0
    n = len(items)
    while i < n:
        j = i + 1
        while j < n and items[j][0] == items[i][0]:
            j += 1
        avg_rank = 0.5 * (i + 1 + j)
        for k in range(i, j):
            if items[k][1] == 1:
                rank_sum += avg_rank
        i = j
    np, nn = len(pos), len(neg)
    return (rank_sum - np * (np + 1) / 2.0) / (np * nn)

def lfs_verdict(pos, neg, higher_is_worse=True):
    auc = auroc(pos, neg) if higher_is_worse else auroc(neg, pos)
    if auc is None:
        return None, "-"
    if len(pos) >= 5:
        p25, p75 = _quantile(pos, 0.25), _quantile(pos, 0.75)
        n25, n75 = _quantile(neg, 0.25), _quantile(neg, 0.75)
        non_overlap = (p25 > n75) if higher_is_worse else (p75 < n25)
        if auc >= 0.75 and non_overlap:
            return auc, "separates"
        if auc < 0.70 or (not non_overlap and auc < 0.75):
            return auc, "killed"
        return auc, "inconclusive"
    if higher_is_worse:
        p90 = _quantile(neg, 0.90)
        return auc, ("small-n>p90" if all(v > p90 for v in pos) else "small-n<=p90")
    p10 = _quantile(neg, 0.10)
    return auc, ("small-n<p10" if all(v < p10 for v in pos) else "small-n>=p10")

def print_lfs_summary(rs):
    import math
    def is_num(x):
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x))
    wall_keys = {"cell_over_lfs_wall_min", "cell_over_lfs_wall_p05", "cell_over_lfs_wall_p50", "d_over_lfs_wall_p50", "tol_over_lfs_wall_min"}
    if not any(is_num(r.get(k)) and not (k in wall_keys and r.get("lfs_wall_cancelled") is True) for r in rs for k, _ in LFS_METRICS):
        return
    def vals(rows, k):
        return [float(r[k]) for r in rows if is_num(r.get(k)) and not (k in wall_keys and r.get("lfs_wall_cancelled") is True)]
    print("\n### Local feature size (LFS) separation (#3134 K4 Step 0, per mode and fraction)\n")
    print("Pre-registered rule (Amendment 1): compared per `(mode, fraction)` against `ok` rows in the same cohort. `AUROC >= 0.75` and non-overlapping IQRs -> `separates` (`n >= 5`); `AUROC < 0.70` or overlapping IQRs with `AUROC < 0.75` -> `killed`; else `inconclusive`. For `n < 5`, checked against baseline `p90` (`p10` when smaller is worse). `lfs_min_comp_diag_over_diag` uses reversed direction (smaller = more disparity).\n")
    print("| mode | fraction | class | metric | dir | n_cls | n_ok | cls median [IQR] | ok median [IQR] | ok p90/p10 | AUROC | verdict |")
    print("|---|---|---|---|---|---:|---:|---|---|---:|---:|---|")
    groups = defaultdict(list)
    for r in rs:
        groups[(r["mode"], float(r["fraction"]))].append(r)
    for (mode, frac), gr in sorted(groups.items()):
        ok_all = [r for r in gr if r["verdict"] == "ok"]
        ok_not_over = [r for r in ok_all if (r.get("ms") or 0) < 20000 and (r.get("res_tris") or 0) < 1_000_000]
        classes = [
            ("band-uncertified", [r for r in gr if r["verdict"] == "defect" and "band-uncertified" in (r.get("defects") or "").split(",")], ok_all),
            ("refused / NotResolved", [r for r in gr if r["verdict"] == "refused" and r.get("status") == "NotResolved"], ok_all),
            ("refused / GridTooLarge", [r for r in gr if r["verdict"] == "refused" and r.get("status") == "GridTooLarge"], ok_all),
            ("oversized (>=20s or >=1M)", [r for r in gr if r["verdict"] != "empty" and ((r.get("ms") or 0) >= 20000 or (r.get("res_tris") or 0) >= 1_000_000 or r["verdict"] == "timeout")], ok_not_over),
        ]
        for cname, crows, brows in classes:
            if not crows:
                continue
            for key, hi_worse in LFS_METRICS:
                pv, nv = vals(crows, key), vals(brows, key)
                if not pv or not nv:
                    continue
                auc, v = lfs_verdict(pv, nv, hi_worse)
                pm, p25, p75 = _quantile(pv, 0.5), _quantile(pv, 0.25), _quantile(pv, 0.75)
                nm, n25, n75 = _quantile(nv, 0.5), _quantile(nv, 0.25), _quantile(nv, 0.75)
                tail = _quantile(nv, 0.90 if hi_worse else 0.10)
                dstr = "hi=worse" if hi_worse else "lo=worse"
                print(f"| {mode} | {frac} | {cname} | `{key}` | {dstr} | {len(pv)} | {len(nv)} | {pm:.3f} [{p25:.3f}, {p75:.3f}] | {nm:.3f} [{n25:.3f}, {n75:.3f}] | {tail:.3f} | {auc:.3f} | {v} |")

HAS_RESULT = ("Success", "LargePartMissing")

def versions(paths):
    """#4492: the four versions of the defaults (Versions.cs). A version that was not run has A's numbers. The rules are those of the registration on the issue."""
    rs, seen = [], set()
    for r in base.load_rows(paths):
        if r["case"] not in seen:
            seen.add(r["case"]); rs.append(r)
    good = [r for r in rs if r.get("A_status") in HAS_RESULT]
    # a version that threw (eg out of memory) leaves no numbers: the offset counts for no version, and is named
    failed = [r for r in good if any(not r.get(n + "_same") and r.get(n + "_ms") is None for n in ("A", "D", "K", "DK"))]
    good = [r for r in good if r not in failed]
    print(f"## Four versions of the MeshOffset defaults ({len(rs)} offsets of {len({r['id'] for r in rs})} models, {len(good)} with a result)\n")
    print("Other verdicts: " + (", ".join(f"{k} {n}" for k, n in Counter(r["verdict"] for r in rs if r not in good).most_common()) or "none") + "\n")
    if failed:
        print(f"**{len(failed)} offsets ended with an error in a version and are left out of every number below:**\n")
        for r in failed:
            print(f"- {r['id']} {r['mode']} {r['fraction']}: no result of " + ", ".join(n for n in ("A", "D", "K", "DK") if not r.get(n + "_same") and r.get(n + "_ms") is None) + f" ({r['verdict']} {r.get('error', '')})")
        print()
    def v(r, n, k):
        return r.get(f"A_{k}") if r.get(n + "_same") else r.get(f"{n}_{k}")
    def judge(r, n):
        if r.get(n + "_same") or n == "A":
            return "same"
        if v(r, n, "status") not in HAS_RESULT or v(r, n, "false_complete") or v(r, n, "clean") not in ("", "skipped") or not v(r, n, "closed") or not v(r, n, "free"):
            return "WRONG"
        a, b = r["A_missing_pct"], v(r, n, "missing_pct")
        if (r["A_complete"] and not v(r, n, "complete")) or (r["A_cert"] and not v(r, n, "cert")) or b >= a + 0.1:
            return "worse"
        if (not r["A_complete"] and v(r, n, "complete")) or (b <= 0.5 * a and b <= a - 0.1):
            return "better"
        return "same"
    N = ("A", "D", "K", "DK")
    t0 = sum(r["A_ms"] for r in good) or 1
    print("| version | run | complete | certified | missing > 0.1 % | > 1 % | false complete | better | worse | WRONG | time s | factor | slowest s | extra s, largest | peak MB, largest |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for n in N:
        c = Counter(judge(r, n) for r in good)
        t = [v(r, n, "ms") for r in good]
        share = lambda q: sum(1 for r in good if (v(r, n, "missing_pct") or 0) > q)
        print(f"| {n} | {sum(1 for r in good if not r.get(n + '_same'))} | {sum(1 for r in good if v(r, n, 'complete'))} | {sum(1 for r in good if v(r, n, 'cert'))} | {share(.1)} | {share(1)} | "
              f"{sum(1 for r in good if v(r, n, 'false_complete'))} | {c['better']} | {c['worse']} | {c['WRONG']} | {sum(t) / 1000:.0f} | {sum(t) / t0:.2f} | {max(t, default=0) / 1000:.0f} | "
              f"{max((x - r['A_ms'] for x, r in zip(t, good)), default=0) / 1000:.0f} | {max((v(r, n, 'mb') for r in good), default=0):.0f} |")
    # K only where surface is missing: from the same rows
    for n in ("K", "DK"):
        t = [r["A_ms"] if r["A_complete"] and r.get("D_same") else v(r, n, "ms") for r in good]
        c = Counter(judge(r, n) for r in good if not r["A_complete"])
        print(f"\n{n} only where surface is missing: time factor {sum(t) / t0:.2f}, better {c['better']}, worse {c['worse']}, WRONG {c['WRONG']}")
    print("\n### Offsets that are not complete with A, or not the same with another version\n")
    print("| id | tris | mode | fraction | " + " | ".join(f"{n}: missing %, bound / d, s, MB" for n in N) + " | reason (A) |")
    print("|---|---|---|---|" + "---|" * (len(N) + 1))
    def cell(r, n):
        if r.get(n + "_same"):
            return "as A"
        if v(r, n, "status") not in HAS_RESULT:
            return str(v(r, n, "status"))
        mark = "certified" if v(r, n, "cert") else "complete" if v(r, n, "complete") else "lacks"
        j = judge(r, n)
        return f"{mark} {v(r, n, 'missing_pct'):.2f}, {v(r, n, 'bound'):.2f}, {v(r, n, 'ms') / 1000:.1f}, {v(r, n, 'mb'):.0f}" + ("" if j == "same" else f" **{j}**")
    for r in sorted(good, key=lambda r: (int(r["id"]), r["mode"], float(r["fraction"]))):
        if not r["A_complete"] or any(judge(r, n) != "same" for n in N):
            print(f"| {r['id']} | {r['tris']} | {r['mode']} | {r['fraction']} | " + " | ".join(cell(r, n) for n in N) + f" | {r.get('A_reason', '')} |")
    return 0

def main():
    if len(sys.argv) > 1 and sys.argv[1] == "summary":
        a = sys.argv[2:]
        i = a.index("--mitered") if "--mitered" in a else len(a)
        if i == 0:
            sys.exit("summary needs rows")
        return summary(a[:i], a[i + 1:])
    if len(sys.argv) > 1 and sys.argv[1] == "versions":
        return versions(sys.argv[2:])
    if len(sys.argv) > 1 and sys.argv[1] == "run" and "--tool" not in sys.argv:
        sys.argv += ["--tool", os.path.join(HERE, "bin", "Release", "net10.0", "MeshOffsetThingi.dll")]
    base.main()

if __name__ == "__main__":
    sys.exit(main())
