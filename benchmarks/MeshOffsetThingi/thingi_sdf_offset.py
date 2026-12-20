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
          "(no degenerate triangle), SelfIntersectionFree and BandCertified; `defect` = Success with one of these not met; `refused-input` = InvalidInput / NotClosed / "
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
    return 0

def main():
    if len(sys.argv) > 1 and sys.argv[1] == "summary":
        a = sys.argv[2:]
        i = a.index("--mitered") if "--mitered" in a else len(a)
        if i == 0:
            sys.exit("summary needs rows")
        return summary(a[:i], a[i + 1:])
    if len(sys.argv) > 1 and sys.argv[1] == "run" and "--tool" not in sys.argv:
        sys.argv += ["--tool", os.path.join(HERE, "bin", "Release", "net10.0", "MeshOffsetThingi.dll")]
    base.main()

if __name__ == "__main__":
    sys.exit(main())
