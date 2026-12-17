#!/usr/bin/env python3
"""Alternating A/B measurement of the BooleanComparison `profile` command (workflow benchmark-ab.yml).

Two modes. `--switch NAME` (one build): ONE `profile --ab NAME` process loads each case once, warms up and interleaves side A
(switch off) and side B (switch on) for every repeat, in alternating order (AB, BA, ...): no process start, JIT or heap noise
between the sides. Without `--switch` (two builds or two option strings): the runs alternate A, B, A, B, ... as separate
processes in one job on one machine (two refs cannot share a process), so a slow or noisy runner moves both sides alike. Per case and operation the
report gives the median time of each side, the ratio, whether the ranges overlap and whether the result hashes are equal.
Only numbers and model ids are printed: no mesh, no geometry, nothing is pushed or uploaded.

  benchmark_ab.py run --dll-a A.dll --switch footprint --cases dir1,dir2 --pairs 5      (in one process; the switch of `profile --ab`)
  benchmark_ab.py run --dll-a A.dll --dll-b B.dll --args-a "--x off" --args-b "--x on" \
      --cases dir1,dir2 --ops union,difference --pairs 5 [--common "--safe-rounding"] [--timeout 900]
  benchmark_ab.py fetch <id>... --cache <dir> --work <dir>       the Thingi10K models of the ids, exported as A.off / B.off
"""
import argparse, json, os, re, shlex, statistics as st, subprocess, sys, time

MAX_JOB_SECONDS = 330 * 60   # timeout-minutes of the workflow job: pairs * timeout * 2 sides must fit in it

REGRESSION_RATIO = 1.02      # B more than 2 % slower than A ...
# ... and the ranges do not overlap (min of B above max of A): a regression; anything else is noise (CLAUDE.md, never slower)


def _json_rows(stdout):
    for line in stdout.splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "case" in r and "op" in r and "ms" in r:
            yield r, {"ms": [float(x) for x in r["ms"]], "hash": r.get("hash", ""), "ok": bool(r.get("ok", True)), "clean": r.get("rounding_clean")}


def parse_rows(stdout):
    """The JSON lines of one plain `profile` run: {(case, op): {"ms": [...], "hash": str, "ok": bool}}"""
    return {(r["case"], r["op"]): v for r, v in _json_rows(stdout) if "side" not in r}


def switch_runs(stdout):
    """The rows of one `profile --ab` process (lines with "side" A or B): one run per repeat and side: (runs_a, runs_b)."""
    sides = {"A": [], "B": []}
    for r, v in _json_rows(stdout):
        runs = sides.get(r.get("side"))
        if runs is None:
            continue
        for i, t in enumerate(v["ms"]):
            while len(runs) <= i:
                runs.append({})
            runs[i][(r["case"], r["op"])] = {"ms": [t], "hash": v["hash"], "ok": v["ok"], "clean": v["clean"]}
    return sides["A"], sides["B"]


def _clean(values):
    """rounding_clean of the runs of a case (profile --safe-rounding): False if any run was not clean, True if all were, None if no run reported it"""
    known = [v for v in values if v is not None]
    return None if not known else all(known)


def summarize(runs_a, runs_b, expected=None):
    """runs_a, runs_b: lists (one entry per pair) of parse_rows results. expected: the number of runs each side must have for a case
    (the pairs); fewer on both sides, or no timing at all, is incomplete. Returns the table rows."""
    keys = sorted(set().union(*[set(r) for r in runs_a + runs_b])) if (runs_a or runs_b) else []
    out = []
    for k in keys:
        ta = [min(r[k]["ms"]) for r in runs_a if k in r and r[k]["ms"]]
        tb = [min(r[k]["ms"]) for r in runs_b if k in r and r[k]["ms"]]
        ha = {r[k]["hash"] for r in runs_a if k in r}
        hb = {r[k]["hash"] for r in runs_b if k in r}
        row = {"case": k[0], "op": k[1], "n_a": len(ta), "n_b": len(tb), "hash_equal": ha == hb and len(ha) == 1, "ok": all(r[k]["ok"] for r in runs_a + runs_b if k in r), "clean_a": _clean([r[k].get("clean") for r in runs_a if k in r]), "clean_b": _clean([r[k].get("clean") for r in runs_b if k in r]), "incomplete": len(ta) != len(tb) or not ta or (expected is not None and len(ta) < expected)}
        if ta and tb:
            ma, mb = st.median(ta), st.median(tb)
            row.update(median_a=ma, median_b=mb, ratio=mb / ma if ma > 0 else float("nan"), min_a=min(ta), max_a=max(ta), min_b=min(tb), max_b=max(tb))
            row["overlap"] = not (min(tb) > max(ta) or min(ta) > max(tb))
            row["regression"] = row["ratio"] > REGRESSION_RATIO and min(tb) > max(ta)
        else:
            row.update(regression=False, overlap=True, ratio=float("nan"))
        out.append(row)
    return out


def _word(c):
    return "-" if c is None else ("yes" if c else "NO")


def _clean_text(r):
    return "%s / %s" % (_word(r.get("clean_a")), _word(r.get("clean_b")))


def unclean_regression(r):
    """B is not rounding-clean where A is: a result that got worse (both unclean: known, shown in the table and the log, not a failure)"""
    return r.get("clean_a") is True and r.get("clean_b") is False


def report(rows, label_a="A", label_b="B"):
    lines = ["| case | op | n | median %s ms | median %s ms | ratio B/A | ranges overlap | hashes equal | rounding clean A / B | verdict |" % (label_a, label_b), "|---|---|---:|---:|---:|---:|---|---|---|---|"]
    for r in rows:
        if "median_a" not in r:
            lines.append("| %s | %s | %d/%d | - | - | - | - | %s | %s | missing |" % (r["case"], r["op"], r["n_a"], r["n_b"], "yes" if r["hash_equal"] else "NO", _clean_text(r)))
            continue
        verdict = "REGRESSION" if r["regression"] else ("faster" if r["ratio"] < 1 / REGRESSION_RATIO and not r["overlap"] else "no difference shown")
        if r["incomplete"]:
            verdict = "INCOMPLETE"
        if not r["hash_equal"]:
            verdict = "HASH DIFFERS"
        if unclean_regression(r):
            verdict = "REGRESSION (NOT CLEAN)"
        elif (r.get("clean_a") is False or r.get("clean_b") is False) and verdict in ("no difference shown", "faster"):
            verdict = "not clean on both sides (known)" if r.get("clean_a") is False and r.get("clean_b") is False else "NOT CLEAN"
        lines.append("| %s | %s | %d/%d | %.0f | %.0f | %.3f | %s | %s | %s | %s |" % (
            r["case"], r["op"], r["n_a"], r["n_b"], r["median_a"], r["median_b"], r["ratio"], "yes" if r["overlap"] else "no", "yes" if r["hash_equal"] else "NO", _clean_text(r), verdict))
    return "\n".join(lines) + "\n"


def exit_code(rows):
    return 1 if any(r["regression"] or not r["hash_equal"] or not r["ok"] or r["incomplete"] or unclean_regression(r) for r in rows) else 0


def run_profile(dll, extra, common, cases, ops, repeat, timeout):
    """One `profile` process. On a failure only the exit code is reported: the command (runner paths) and stderr (an exception
    message could carry coordinates) are not echoed."""
    cmd = ["dotnet", dll, "profile", "--repeat", str(repeat), "--ops", ops] + shlex.split(common) + shlex.split(extra) + cases
    t0 = time.time()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=dict(os.environ, BOOLCMP_REPAIR_DIAG="2", BOOLCMP_CONTACT_CAP="200000", BOOLCMP_CENSUS="1"))
    except subprocess.TimeoutExpired:
        sys.stderr.write("profile timed out after %d s\n" % timeout)
        raise SystemExit(2)
    if p.returncode != 0:
        sys.stderr.write("profile failed with exit code %d\n" % p.returncode)
        raise SystemExit(2)
    # the quality lines of the tool (case, operation, rounding_clean, the repair's remaining defects, NotCleanReason: numbers and category
    # names, no geometry) go to the log; the JSON rows below are parsed, every other line is dropped as before
    for line in p.stdout.splitlines():
        if line.startswith("quality "):
            print(line[:400], flush=True)
        elif line.startswith("diag") or line.startswith("census"):
            print(line[:1500], flush=True)
    return p.stdout, time.time() - t0


def check_bounds(pairs, timeout, cases=1):
    """cases: the number of processes that each get the full 2 * pairs * timeout (the in-process switch mode runs one process per case,
    each allowed timeout * 2 * pairs; the separate-process mode has one 2 * pairs * timeout in all). The worst case of all of them must fit
    in the job (#2529 item 2)."""
    if pairs < 1:
        raise SystemExit("pairs must be at least 1")
    if timeout < 1:
        raise SystemExit("timeout_s must be at least 1")
    if cases < 1:
        raise SystemExit("at least one case is needed")
    if cases * 2 * pairs * timeout > MAX_JOB_SECONDS:
        raise SystemExit("%d * 2 * pairs * timeout_s exceeds the job limit of %d s" % (cases, MAX_JOB_SECONDS))


def cmd_run(a):
    cases = [c for c in a.cases.split(",") if c]
    check_bounds(a.pairs, a.timeout, len(cases) if a.switch else 1)
    runs_a, runs_b = [], []
    if a.switch:
        # in-process: one process per case, a.pairs repeats of both sides each, interleaved by the tool
        for c in cases:
            out, secs = run_profile(a.dll_a, "--ab " + shlex.quote(a.switch), a.common, [c], a.ops, a.pairs, a.timeout * 2 * a.pairs)
            ra, rb = switch_runs(out)
            for i, r in enumerate(ra):
                (runs_a.append(r) if i >= len(runs_a) else runs_a[i].update(r))
            for i, r in enumerate(rb):
                (runs_b.append(r) if i >= len(runs_b) else runs_b[i].update(r))
            print("case %s: %.0f s" % (os.path.basename(c), secs), flush=True)
        header = "switch `%s` off (A) / on (B), in one process" % a.switch
    else:
        for i in range(a.pairs):
            # alternate the order of the two sides in every pair (AB, BA, AB, ...) so that a drift does not favour one side
            order = [("A", a.dll_a, a.args_a), ("B", a.dll_b or a.dll_a, a.args_b)]
            if i % 2:
                order.reverse()
            for side, dll, args in order:
                out, secs = run_profile(dll, args, a.common, cases, a.ops, a.repeat, a.timeout)
                rows = parse_rows(out)
                (runs_a if side == "A" else runs_b).append(rows)
                print("pair %d side %s: %d rows, %.0f s" % (i + 1, side, len(rows), secs), flush=True)
        header = "A: `%s`, B: `%s`, separate processes" % (a.args_a, a.args_b)
    rows = summarize(runs_a, runs_b, a.pairs)
    text = report(rows, a.label_a, a.label_b)
    print(text)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as f:
            f.write("### benchmark-ab (%s, common `%s`, %d pairs)\n\n%s\n" % (header, a.common, a.pairs, text))
    return exit_code(rows)


def valid_id(tid):
    return re.fullmatch(r"[0-9]+", tid) is not None


def cmd_fetch(a):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import runtime_watch
    dirs = []
    for tid in a.ids:
        if not valid_id(tid):
            raise SystemExit("not a numeric Thingi10K id")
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
    r.add_argument("--dll-a", required=True); r.add_argument("--dll-b", default=None)
    r.add_argument("--switch", default="", help="in-process A/B of this `profile --ab` switch (one build, dll-a)")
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
