#!/usr/bin/env python3
"""Alternating A/B measurement of the BooleanComparison `profile` command (workflow benchmark-ab.yml).

A and B are two builds (library refs) and/or two option strings of `profile` (a switch). The runs alternate A, B, A, B, ...
as separate processes in one job on one machine, so a slow or noisy runner moves both sides alike. Per case and operation the
report gives the median time of each side, the ratio, whether the ranges overlap and whether the result hashes are equal.
Only numbers and model ids are printed: no mesh, no geometry, nothing is pushed or uploaded.

  benchmark_ab.py run --dll-a A.dll --dll-b B.dll --args-a "--footprint off" --args-b "--footprint on" \
      --cases dir1,dir2 --ops union,difference --pairs 5 [--common "--safe-rounding"] [--timeout 900]
  benchmark_ab.py fetch <id>... --cache <dir> --work <dir>       the Thingi10K models of the ids, exported as A.off / B.off
"""
import argparse, json, os, shlex, statistics as st, subprocess, sys, time

REGRESSION_RATIO = 1.02      # B more than 2 % slower than A ...
# ... and the ranges do not overlap (min of B above max of A): a regression; anything else is noise (CLAUDE.md, never slower)


def parse_rows(stdout):
    """The JSON lines of one `profile` run: {(case, op): {"ms": [...], "hash": str, "ok": bool}}"""
    rows = {}
    for line in stdout.splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "case" in r and "op" in r and "ms" in r:
            rows[(r["case"], r["op"])] = {"ms": [float(x) for x in r["ms"]], "hash": r.get("hash", ""), "ok": bool(r.get("ok", True))}
    return rows


def summarize(runs_a, runs_b):
    """runs_a, runs_b: lists (one entry per pair) of parse_rows results. Returns the table rows and the verdict."""
    keys = sorted(set().union(*[set(r) for r in runs_a + runs_b])) if (runs_a or runs_b) else []
    out = []
    for k in keys:
        ta = [min(r[k]["ms"]) for r in runs_a if k in r and r[k]["ms"]]
        tb = [min(r[k]["ms"]) for r in runs_b if k in r and r[k]["ms"]]
        ha = {r[k]["hash"] for r in runs_a if k in r}
        hb = {r[k]["hash"] for r in runs_b if k in r}
        row = {"case": k[0], "op": k[1], "n_a": len(ta), "n_b": len(tb), "hash_equal": ha == hb and len(ha) == 1, "ok": all(r[k]["ok"] for r in runs_a + runs_b if k in r)}
        if ta and tb:
            ma, mb = st.median(ta), st.median(tb)
            row.update(median_a=ma, median_b=mb, ratio=mb / ma if ma > 0 else float("nan"), min_a=min(ta), max_a=max(ta), min_b=min(tb), max_b=max(tb))
            row["overlap"] = not (min(tb) > max(ta) or min(ta) > max(tb))
            row["regression"] = row["ratio"] > REGRESSION_RATIO and min(tb) > max(ta)
        else:
            row.update(regression=False, overlap=True, ratio=float("nan"))
        out.append(row)
    return out


def report(rows, label_a="A", label_b="B"):
    lines = ["| case | op | n | median %s ms | median %s ms | ratio B/A | ranges overlap | hashes equal | verdict |" % (label_a, label_b), "|---|---|---:|---:|---:|---:|---|---|---|"]
    for r in rows:
        if "median_a" not in r:
            lines.append("| %s | %s | %d/%d | - | - | - | - | %s | missing |" % (r["case"], r["op"], r["n_a"], r["n_b"], "yes" if r["hash_equal"] else "NO"))
            continue
        verdict = "REGRESSION" if r["regression"] else ("faster" if r["ratio"] < 1 / REGRESSION_RATIO and not r["overlap"] else "no difference shown")
        if not r["hash_equal"]:
            verdict = "HASH DIFFERS"
        lines.append("| %s | %s | %d/%d | %.0f | %.0f | %.3f | %s | %s | %s |" % (
            r["case"], r["op"], r["n_a"], r["n_b"], r["median_a"], r["median_b"], r["ratio"], "yes" if r["overlap"] else "no", "yes" if r["hash_equal"] else "NO", verdict))
    return "\n".join(lines) + "\n"


def exit_code(rows):
    return 1 if any(r["regression"] or not r["hash_equal"] or not r["ok"] for r in rows) else 0


def run_once(dll, args, common, cases, ops, repeat, timeout):
    cmd = ["dotnet", dll, "profile", "--repeat", str(repeat), "--ops", ops] + shlex.split(common) + shlex.split(args) + cases
    t0 = time.time()
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if p.returncode != 0:
        sys.stderr.write("profile failed (%d): %s\n%s\n" % (p.returncode, " ".join(cmd), p.stderr[-2000:]))
        raise SystemExit(2)
    return parse_rows(p.stdout), time.time() - t0


def cmd_run(a):
    cases = [c for c in a.cases.split(",") if c]
    runs_a, runs_b = [], []
    for i in range(a.pairs):
        # alternate the order of the two sides in every pair (AB, BA, AB, ...) so that a drift does not favour one side
        order = [("A", a.dll_a, a.args_a), ("B", a.dll_b, a.args_b)]
        if i % 2:
            order.reverse()
        for side, dll, args in order:
            rows, secs = run_once(dll, args, a.common, cases, a.ops, a.repeat, a.timeout)
            (runs_a if side == "A" else runs_b).append(rows)
            print("pair %d side %s: %d rows, %.0f s" % (i + 1, side, len(rows), secs), flush=True)
    rows = summarize(runs_a, runs_b)
    text = report(rows, a.label_a, a.label_b)
    print(text)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as f:
            f.write("### benchmark-ab (A: `%s %s`, B: `%s %s`, %d pairs)\n\n%s\n" % (a.dll_a, a.args_a, a.dll_b, a.args_b, a.pairs, text))
    return exit_code(rows)


def cmd_fetch(a):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import runtime_watch
    dirs = []
    for tid in a.ids:
        if not tid.isdigit():
            raise SystemExit("not a numeric Thingi10K id: %r" % tid)
        stl = runtime_watch.fetch_thingi(tid, a.cache)
        work = os.path.join(a.work, tid)
        os.makedirs(work, exist_ok=True)
        subprocess.run(["dotnet", a.export_dll, "export", stl, work], check=True)
        dirs.append(work)
    print(",".join(dirs))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("run")
    r.add_argument("--dll-a", required=True); r.add_argument("--dll-b", required=True)
    r.add_argument("--args-a", default=""); r.add_argument("--args-b", default="")
    r.add_argument("--common", default="--safe-rounding")
    r.add_argument("--cases", required=True); r.add_argument("--ops", default="union,difference")
    r.add_argument("--pairs", type=int, default=5); r.add_argument("--repeat", type=int, default=1)
    r.add_argument("--timeout", type=int, default=900)
    r.add_argument("--label-a", default="A"); r.add_argument("--label-b", default="B")
    f = sp.add_parser("fetch")
    f.add_argument("ids", nargs="+"); f.add_argument("--cache", required=True); f.add_argument("--work", required=True)
    f.add_argument("--export-dll", required=True)
    a = ap.parse_args(argv)
    return cmd_run(a) if a.cmd == "run" else cmd_fetch(a)


if __name__ == "__main__":
    sys.exit(main())
