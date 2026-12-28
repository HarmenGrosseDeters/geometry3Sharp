#!/usr/bin/env python3
"""The re-run alone of the job time-rule, spread over several runs (owner 2026-12-28; docs/internal/qa/ci-and-gates.md).

The tests of 5 s or more in the full run are run again alone, but they need not fit into one job. They run in chunks of methods;
no chunk starts after --budget-seconds, and the one that runs at --stop-seconds is killed. What did not get a result alone is
written to --pending-out; tools/trx_durations.py --unmeasured-not-judged does not judge it in this run, and the next run, which
reads that list (--pending), takes it first. A method whose chunk was started and not finished is counted, and goes behind the
others, so one test that hangs cannot keep the rest from their turn.

Usage:
    python3 tools/time_rule_rerun.py full/*.trx [--isolated alone.trx] [--pending old.txt] --pending-out pending.txt
        --results DIR --budget-seconds N --stop-seconds N
"""

import argparse
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import trx_durations as td  # noqa: E402

CHUNK_SECONDS = 180          # the expected time of one chunk
ALONE_FACTOR = 3             # a test takes about this many times less alone than in the full run
MAX_CHUNK_METHODS = 100      # (the filter has to fit on a command line)
PROJECT = ["tests/geometry3Sharp.Tests", "-c", "Release", "-f", "net10.0"]


def flagged_methods(rows, isolated, threshold):
    """-> {Namespace.Class.Method: summed full-run seconds} of the tests of threshold seconds or more without a passed result alone"""
    out = {}
    for name, sec in td.missing_from_rerun(rows, isolated, threshold):
        method = name.split("(")[0]
        out[method] = out.get(method, 0.0) + sec
    return out


def read_pending(path):
    """-> {method: how often its chunk was started without a result}; no file: nothing pending"""
    if not path or not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return {m: int(n) for n, m in (line.rstrip("\n").split(" ", 1) for line in f if line.strip())}


def order(methods, pending):
    """left over from the last run first, then the others, the longest first; what was started and not finished goes last"""
    return sorted(methods, key=lambda m: (pending.get(m, 0), m not in pending, -methods[m], m))


def chunks(ordered, methods):
    chunk, seconds = [], 0.0
    for m in ordered:
        chunk.append(m)
        seconds += methods[m] / ALONE_FACTOR
        if seconds >= CHUNK_SECONDS or len(chunk) >= MAX_CHUNK_METHODS:
            yield chunk
            chunk, seconds = [], 0.0
    if chunk:
        yield chunk


def run_chunk(chunk, results, number, timeout):
    """runs the methods alone, one class at a time; kills the whole process tree at the timeout"""
    expression = "Category!=Nightly&(" + "|".join("FullyQualifiedName~" + m for m in chunk) + ")"
    command = ["dotnet", "test", *PROJECT, "--no-build", "--filter", expression, "--logger", f"trx;LogFileName=flagged-{number}.trx",
               "--results-directory", results, "--", "xUnit.ParallelizeTestCollections=false"]
    process = subprocess.Popen(command, start_new_session=True)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def rerun(methods, pending, results, budget, stop, run=run_chunk, clock=time.monotonic, start=None):
    """runs chunks while the budget lasts; -> {method: count} of what has no passed result afterwards"""
    start = clock() if start is None else start
    started, passed = set(), set()
    for number, chunk in enumerate(chunks(order(methods, pending), methods)):
        elapsed = clock() - start
        if elapsed >= budget:
            break
        run(chunk, results, number, stop - elapsed)
        started.update(chunk)
        trx = os.path.join(results, f"flagged-{number}.trx")
        if os.path.exists(trx):
            rows = td.read_trx(trx)
            ok = {n.split("(")[0] for n, _, outcome, _ in rows if outcome == "Passed"}
            failed = {n.split("(")[0] for n, _, outcome, _ in rows if outcome != "Passed"}
            passed.update((ok - failed) & set(chunk))
    return {m: pending.get(m, 0) + (m in started) for m in methods if m not in passed}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("trx", nargs="+", help="the trx of the full run")
    p.add_argument("--isolated", help="trx of the job isolated")
    p.add_argument("--pending", help="the list the last run left")
    p.add_argument("--pending-out", required=True)
    p.add_argument("--results", required=True)
    p.add_argument("--threshold", type=float, default=5.0)
    p.add_argument("--budget-seconds", type=float, required=True)
    p.add_argument("--stop-seconds", type=float, required=True)
    a = p.parse_args(argv)
    start = time.monotonic()
    rows = [r for f in a.trx for r in td.read_trx(f)]
    isolated = td.read_trx(a.isolated) if a.isolated and os.path.exists(a.isolated) else []
    methods = flagged_methods(rows, isolated, a.threshold)
    if methods:
        subprocess.run(["dotnet", "build", *PROJECT], check=True)
    left = rerun(methods, read_pending(a.pending), a.results, a.budget_seconds, a.stop_seconds, start=start)
    with open(a.pending_out, "w", encoding="utf-8", newline="\n") as f:
        f.writelines(f"{n} {m}\n" for m, n in sorted(left.items()))
    print(f"{len(methods) - len(left)} of {len(methods)} methods measured alone, {len(left)} left for the next run")
    return 0


if __name__ == "__main__":
    sys.exit(main())
