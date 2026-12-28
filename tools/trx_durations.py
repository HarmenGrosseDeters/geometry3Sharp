#!/usr/bin/env python3
"""List the slowest tests of one or more .trx files and check the test tiers (docs/internal/QA.md, "Test tiers").

Tests that take at least --threshold seconds must carry [Trait("Category", "Slow")] (the draft tier of CI skips
them). The trx of a full run records each test's duration but not its traits, so the tagged tests come from a
list: the output of `dotnet test --no-build --list-tests --filter "Category=Slow"` (--slow-list; the lines with the
test names are indented). This script lists the tests above the threshold that are not on it.

Ratchet (CLAUDE.md, "Test time"): with --backlog FILE the script fails for
  - a test of more than --max-seconds (default 10) whose method is not on the backlog,
  - a test of --fail-from seconds or more (default 7) without the trait Slow whose method is not on the backlog (the rule is 5 s,
    --threshold, and tests from there to --fail-from are reported as warnings only: the CI runner's timings vary by a
    second or two around the line),
  - a backlog entry that names no test of the run (renamed or deleted: remove it),
  - with --backlog-base FILE, a backlog entry that the base branch's list does not have (the list only shrinks).
The backlog (tests/geometry3Sharp.Tests/SLOW_BACKLOG.txt) has one `Class.Method` per line (nested classes as
`Outer+Inner.Method`, all rows of a theory together), `#` starts a comment. --make-backlog FILE writes one from the
trx: every method with a row of --backlog-from seconds or more (default 4: a margin under the threshold, the CI
runner is not the machine the list was made on).

Isolated re-run (contention): in a full run the test classes and the library's parallel loops compete for the cores, so a
test takes several times its time alone (RemeshReduceCampaignTests.Reducer 3 to 95 s between runs of the same code, 6 s
alone). The rule is judged on the time alone:
  - --rerun-filter FILE (with --slow-list and --backlog, no trx) writes the expression for the tests tagged Slow and the
    backlog methods: the candidates, known before the full run, so CI re-runs them in a job parallel to it;
  - --flag-filter FILE writes a `dotnet test --filter` expression for every method with a row of --threshold seconds or
    more (or of --flag-from); with --isolated, only for the rows that have no passed result alone yet (CI: the tests above
    the threshold in the full run that are neither Slow nor on the backlog, run alone before they are judged);
  - the flagged tests run again alone (`dotnet test --no-build --filter "$(cat FILE)" --logger trx -- xUnit.ParallelizeTestCollections=false`), and --isolated TRX... gives that trx: the time of a test in it replaces its time in the full run for
    the ratchet and the lists (the full-run time stays in the report as "full run N s"). Rows that were not re-run keep
    their full-run time.

Usage:
    python3 tools/trx_durations.py <file.trx>... [--slow-list <file>] [--top N] [--threshold SECONDS]
        [--fail-above SECONDS] [--backlog FILE [--backlog-base FILE] [--max-seconds S]] [--summary <markdown file>]
    python3 tools/trx_durations.py <file.trx> --make-backlog FILE [--backlog-from SECONDS]

Exit code 1 when an untagged test took --fail-above seconds or more (default: never fail, report only).
"""

import argparse
import os
import sys
import xml.etree.ElementTree as ET

NS = {"t": "http://microsoft.com/schemas/VisualStudio/TeamTest/2010"}
SLOW = "Slow"


def parse_duration(text):
    """'hh:mm:ss.fffffff' -> seconds."""
    if not text:
        return 0.0
    h, m, s = text.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def read_slow_list(path):
    """The test names of a `dotnet test --list-tests` output (the indented lines)."""
    with open(path, encoding="utf-8") as f:
        return {line.strip() for line in f if line.startswith("    ") and line.strip()}


def read_trx(path):
    """-> list of (name, seconds, outcome, tagged_slow) for the unit tests of a trx file (tagged_slow: a test category
    "Slow" in the trx, which only some loggers write; see read_slow_list)."""
    root = ET.parse(path).getroot()
    tests = {}
    for ut in root.iterfind(".//t:UnitTest", NS):
        cats = {c.get("TestCategory") for c in ut.iterfind(".//t:TestCategoryItem", NS)}
        method = ut.find("t:TestMethod", NS)
        key = ut.get("id")
        tests[key] = (ut.get("name"), SLOW in cats, method.get("className") if method is not None else "")
    rows = []
    for r in root.iterfind(".//t:UnitTestResult", NS):
        name, slow, cls = tests.get(r.get("testId"), (r.get("testName"), False, ""))
        rows.append((cls + "." + r.get("testName") if cls and not r.get("testName").startswith(cls) else r.get("testName"),
                     parse_duration(r.get("duration")), r.get("outcome"), slow))
    return rows


def class_of(full_name):
    """The test class of a test display name (the part before the method; theory rows have parameters in brackets)."""
    head = full_name.split("(")[0]
    return head.rsplit(".", 1)[0] if "." in head else head


def by_class(rows, top):
    """-> (the per-trx-free summary lines) the summed duration per test class, the `top` largest first, for rebalancing the shards of
    the job linux (tools/linux_split.py) from the job log"""
    sums = {}
    for name, sec, _, _ in rows:
        c = class_of(name).split(".")[-1]
        n, t = sums.get(c, (0, 0.0))
        sums[c] = (n + 1, t + sec)
    lines = [f"Summed duration per test class ({len(sums)} classes), the {top} largest:"]
    for c, (n, t) in sorted(sums.items(), key=lambda kv: -kv[1][1])[:top]:
        lines.append(f"  {t:8.1f} s  {n:5d} tests  {c}")
    return lines


def method_key(full_name):
    """`Class.Method` of a test display name (namespace and theory arguments dropped, nested classes as Outer+Inner)."""
    head = full_name.split("(")[0]
    cls, _, method = head.rpartition(".")
    return cls.split(".")[-1] + "." + method


def read_backlog(path):
    with open(path, encoding="utf-8") as f:
        return {line.split("#")[0].strip() for line in f if line.split("#")[0].strip()}


def max_by_method(rows):
    result = {}
    for name, sec, _, _ in rows:
        k = method_key(name)
        result[k] = max(result.get(k, 0.0), sec)
    return result


def make_backlog(rows, floor):
    return sorted(k for k, v in max_by_method(rows).items() if v >= floor)


def flag_filter(rows, threshold):
    """-> a `dotnet test --filter` expression (FullyQualifiedName~Class.Method joined by |) for the methods with a row of
    threshold seconds or more; the namespace and nested classes (Outer+Inner) are kept, theory arguments dropped."""
    methods = set()
    for name, sec, _, _ in rows:
        if sec >= threshold:
            methods.add(name.split("(")[0])
    return "|".join("FullyQualifiedName~" + m for m in sorted(methods))


def rerun_filter(slow_names, backlog):
    """-> a `dotnet test --filter` expression for the tests that can be above the rule: the tests tagged Slow (their names from
    `--list-tests`, theory arguments dropped) and the methods on the backlog (`Class.Method`). CI re-runs these alone in a job of its
    own, in parallel to the full run, whose trx is not needed to know them (the rule is: a test of 5 s or more carries Slow)."""
    parts = {m.split("(")[0] for m in slow_names} | set(backlog)
    return "|".join("FullyQualifiedName~" + m for m in sorted(parts))


def merge_isolated(rows, isolated):
    """-> (rows with the time alone where a test was re-run, {name: full-run seconds}). A test is matched by its display
    name; a re-run that did not pass keeps the full-run time."""
    alone = {}
    for name, sec, outcome, _ in isolated:
        if outcome == "Passed":
            alone[name] = max(alone.get(name, 0.0), sec)       # (equal display names: the slowest)
    merged, full = [], {}
    for name, sec, outcome, slow in rows:
        if name in alone:
            full[name] = sec
            merged.append((name, alone[name], outcome, slow))
        else:
            merged.append((name, sec, outcome, slow))
    return merged, full


def missing_from_rerun(rows, isolated, threshold):
    """-> [(name, full-run seconds)] for the tests of threshold seconds or more in the full run that the isolated trx has no
    passed result for (the filter missed them, or the re-run failed or was cut off): they stay judged on the full-run time."""
    ok = {name for name, _, outcome, _ in isolated if outcome == "Passed"}
    return sorted(((n, sec) for n, sec, _, _ in rows if sec >= threshold and n not in ok), key=lambda x: -x[1])


def potential_defects(rows, alone_by_name, limit):
    """-> [(name, full-run seconds, seconds alone or None)] for the tests above limit seconds in the run (owner 2026-11-12: a
    test above 20 s in any run, the full run included, is a potential defect and gets an issue with a diagnosis)."""
    return sorted(((n, sec, alone_by_name.get(n)) for n, sec, _, _ in rows if sec > limit), key=lambda x: -x[1])


def ratchet(rows, backlog, base, threshold, max_seconds, fail_from=7.0, unjudged=()):
    """-> list of error lines (the untagged tests from threshold to fail_from are not errors: see untagged_warnings).
    The rows named in `unjudged` are tests of this run, but their time is not judged."""
    errors = []
    for name, sec, _, slow in sorted(rows, key=lambda r: -r[1]):
        if method_key(name) in backlog or name in unjudged:
            continue
        if sec > max_seconds:
            errors.append(f"{sec:.1f} s > {max_seconds:g} s, not on the backlog: {name}")
        elif sec >= max(threshold, fail_from) and not slow:
            errors.append(f"{sec:.1f} s without the trait Slow, not on the backlog: {name}")
    present = {method_key(r[0]) for r in rows}
    for entry in sorted(backlog - present):
        errors.append(f"backlog entry names no test of this run (renamed or deleted: remove it): {entry}")
    if base is not None:
        for entry in sorted(backlog - base):
            errors.append(f"backlog entry that the base branch does not have (the list only shrinks): {entry}")
    return errors


def untagged_warnings(rows, backlog, threshold, fail_from=7.0):
    """The untagged tests from threshold to fail_from seconds that are not on the backlog (reported, not failed)."""
    return [f"{sec:.1f} s without the trait Slow: {name}" for name, sec, _, slow in sorted(rows, key=lambda r: -r[1])
            if threshold <= sec < fail_from and not slow and method_key(name) not in backlog]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("trx", nargs="*")
    p.add_argument("--slow-list", help="output of dotnet test --list-tests --filter Category=Slow")
    p.add_argument("--top", type=int, default=20)
    p.add_argument("--by-class", type=int, metavar="N", default=0, help="also list the N test classes with the largest summed duration, and the sum per trx file")
    p.add_argument("--threshold", type=float, default=5.0)
    p.add_argument("--fail-above", type=float, default=None)
    p.add_argument("--summary")
    p.add_argument("--backlog", help="SLOW_BACKLOG.txt: switches the ratchet on")
    p.add_argument("--backlog-base", help="the base branch's SLOW_BACKLOG.txt (the list must not grow)")
    p.add_argument("--max-seconds", type=float, default=10.0)
    p.add_argument("--report-only", action="store_true", help="print the ratchet's violations (as warnings) but exit 0")
    p.add_argument("--fail-from", type=float, default=7.0, help="untagged tests from this many seconds fail the ratchet (default 7)")
    p.add_argument("--make-backlog", help="write a backlog from the trx to this file and stop")
    p.add_argument("--backlog-from", type=float, default=4.0)
    p.add_argument("--flag-filter", help="write a dotnet test --filter expression for the tests of --flag-from seconds or more and stop")
    p.add_argument("--flag-from", type=float, default=None, help="default: --threshold")
    p.add_argument("--rerun-filter", help="write a dotnet test --filter expression for the tests tagged Slow (--slow-list) and the backlog (--backlog), no trx needed, and stop")
    p.add_argument("--defect-above", type=float, default=20.0, help="tests above this many seconds in any run are listed as potential defects (default 20)")
    p.add_argument("--not-judged", help="with --isolated: methods (one per line, see tools/time_rule_rerun.py) whose flagged tests without a passed result alone are listed, not judged on their full-run time; no file: none")
    p.add_argument("--isolated", nargs="+", help="trx of the flagged tests run again alone: their times replace the full-run times")
    a = p.parse_args(argv)

    if a.rerun_filter:
        expression = rerun_filter(read_slow_list(a.slow_list) if a.slow_list else set(), read_backlog(a.backlog) if a.backlog else set())
        with open(a.rerun_filter, "w", encoding="utf-8", newline="\n") as f:
            f.write(expression)
        print(f"{expression.count('FullyQualifiedName~')} methods to re-run alone")
        return 0
    if not a.trx:
        p.error("a trx file is needed (or --rerun-filter)")
    per_file = {f: read_trx(f) for f in a.trx}
    rows = [r for f in a.trx for r in per_file[f]]
    if a.slow_list:
        names = read_slow_list(a.slow_list)
        rows = [(n, sec, o, slow or n in names) for n, sec, o, slow in rows]
    if a.flag_filter:
        flag_from = a.flag_from if a.flag_from is not None else a.threshold
        flagged = rows
        if a.isolated:      # only what has no passed result alone yet
            done = [r for f in a.isolated for r in read_trx(f)]
            flagged = [(n, sec, "Passed", False) for n, sec in missing_from_rerun(rows, done, flag_from)]
        expression = flag_filter(flagged, flag_from)
        with open(a.flag_filter, "w", encoding="utf-8", newline="\n") as f:
            f.write(expression)
        print(f"{expression.count('FullyQualifiedName~')} methods flagged")
        return 0
    full_run, alone_by_name, missing = {}, {}, []
    original = rows
    if a.isolated:
        isolated_rows = [r for f in a.isolated for r in read_trx(f)]
        missing = missing_from_rerun(rows, isolated_rows, a.flag_from if a.flag_from is not None else a.threshold)
        rows, full_run = merge_isolated(rows, isolated_rows)
        alone_by_name = {n: sec for n, sec, _, _ in rows if n in full_run}
    if a.make_backlog:
        entries = make_backlog(rows, a.backlog_from)
        with open(a.make_backlog, "w", encoding="utf-8", newline="\n") as f:
            f.write("# Tests above the time rule (CLAUDE.md, \"Test time\"): Class.Method, all rows of a theory together.\n"
                    "# The list only shrinks (tools/trx_durations.py --backlog-base): fix a test, then delete its line.\n")
            f.writelines(e + "\n" for e in entries)
        print(f"{len(entries)} entries written")
        return 0
    waiting = set()
    if a.not_judged and os.path.exists(a.not_judged):
        with open(a.not_judged, encoding="utf-8") as f:
            waiting = {line.strip() for line in f if line.strip()}
    unjudged = {n for n, _ in missing if n.split("(")[0] in waiting}
    judged = [r for r in rows if r[0] not in unjudged]
    total = sum(r[1] for r in rows)
    lines = [f"{len(rows)} tests, sum of durations {total:.0f} s" + (f" ({len(full_run)} of them as measured alone)" if full_run else ""), ""]
    def note(name):
        return f"  (full run {full_run[name]:.1f} s)" if name in full_run else ""
    if a.by_class:
        lines += [f"  {sum(r[1] for r in per_file[f]):8.1f} s  {len(per_file[f]):5d} tests  {f}" for f in a.trx]
        lines += ["", *by_class(rows, a.by_class), ""]
    lines.append(f"Slowest {a.top} tests:")
    for name, sec, outcome, slow in sorted(rows, key=lambda r: -r[1])[:a.top]:
        lines.append(f"  {sec:8.1f} s  {'Slow    ' if slow else 'untagged'}  {name}{note(name)}")
    untagged = sorted((r for r in judged if r[1] >= a.threshold and not r[3]), key=lambda r: -r[1])
    tagged_fast = sorted((r for r in rows if r[3] and r[1] < a.threshold / 5), key=lambda r: -r[1])
    lines += ["", f"Tests of {a.threshold:g} s or more without the trait Category=Slow: {len(untagged)}"]
    for name, sec, _, _ in untagged[:50]:
        lines.append(f"  {sec:8.1f} s  {name}{note(name)}")
    if len(untagged) > 50:
        lines.append(f"  ... and {len(untagged) - 50} more")
    lines += ["", f"Tests tagged Slow that took less than {a.threshold / 5:g} s: {len(tagged_fast)} (candidates to untag)"]
    for name, sec, _, _ in tagged_fast[:5]:
        lines.append(f"  {sec:8.1f} s  {name}")
    if missing:
        lines += ["", f"Flagged in the full run but without a passed result in the re-run alone: {len(missing)} ({len(unjudged)} not started "
                  f"yet and not judged this time, the others judged on the full-run time)"]
        lines += [f"  {sec:8.1f} s  {name}{'  (not judged)' if name in unjudged else ''}" for name, sec in missing[:50]]
        if len(missing) > 50:
            lines.append(f"  ... and {len(missing) - 50} more")
    defects = potential_defects(original, alone_by_name, a.defect_above)
    if defects:
        lines += ["", f"Potential defects: {len(defects)} tests above {a.defect_above:g} s in the full run (owner rule 2026-11-12: each gets an issue with a diagnosis)"]
        for name, sec, alone in defects[:50]:
            lines.append(f"  {sec:8.1f} s  {name}" + (f"  (alone {alone:.1f} s)" if alone is not None else "  (not re-run alone)"))
        if len(defects) > 50:
            lines.append(f"  ... and {len(defects) - 50} more")
    errors = []
    if a.backlog:
        backlog = read_backlog(a.backlog)
        base = read_backlog(a.backlog_base) if a.backlog_base else None
        errors = ratchet(rows, backlog, base, a.threshold, a.max_seconds, a.fail_from, unjudged)
        errors = [e + next((note(n) for n in full_run if e.endswith(": " + n)), "") for e in errors]
        warnings = untagged_warnings(judged, backlog, a.threshold, a.fail_from)
        lines += ["", f"Ratchet: backlog of {len(backlog)} methods, {len(errors)} violations, {len(warnings)} warnings (untagged, {a.threshold:g} to {a.fail_from:g} s)"]
        lines += ["  " + e for e in errors[:50]] + ["  warning: " + w for w in warnings[:50]]
    out = "\n".join(lines)
    print(out)
    if a.summary:
        with open(a.summary, "a", encoding="utf-8") as f:
            f.write("### Test tiers\n```\n" + out + "\n```\n")
    if errors and a.report_only:
        print(f"::warning::{len(errors)} violations of the test time rule (CLAUDE.md, Test time), report mode (RATCHET_ENFORCE=0)")
    elif errors:
        print(f"::error::{len(errors)} violations of the test time rule (CLAUDE.md, Test time)")
        return 1
    if a.fail_above is not None and any(r[1] >= a.fail_above for r in untagged):
        print(f"::error::untagged tests of {a.fail_above:g} s or more (tag them with [Slow])")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
