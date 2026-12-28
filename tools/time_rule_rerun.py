#!/usr/bin/env python3
"""The re-run alone of the job time-rule, spread over several runs (owner 2026-12-28; docs/internal/qa/ci-and-gates.md).

The tests of 5 s or more in the full run are run again alone, but they need not fit into one job. They run in chunks of methods;
no chunk starts after --budget-seconds, and the one that runs at --stop-seconds is killed. What did not get a result alone is
written to --pending-out with the number of runs it has waited and the number of times it was started without a result. The
next run reads that list (--pending) and takes the longest waiting first, so every method gets its turn again; a method that
was started without a result runs in a chunk of its own. --not-judged-out names the methods that were never started:
tools/trx_durations.py --not-judged leaves only those out; everything else without a result alone stays judged on its
full-run time (and so does every test when this script fails and writes no file).

Usage:
    python3 tools/time_rule_rerun.py full/*.trx [--isolated alone.trx] [--pending old.txt] --pending-out pending.txt
        --not-judged-out not-judged.txt --results DIR --budget-seconds N --stop-seconds N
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
    """-> {method: (runs waited, starts without a result)}; no file: nothing pending; a damaged line is left out"""
    out = {}
    if not path or not os.path.exists(path):
        return out
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            parts = line.split()
            if len(parts) == 3 and parts[0].isdigit() and parts[1].isdigit():
                out[parts[2]] = (int(parts[0]), int(parts[1]))
    return out


def order(methods, pending):
    """the longest waiting first; among equals one that was never started without a result, then the longest"""
    def key(m):
        waited, failed = pending.get(m, (0, 0))
        return -waited, failed > 0, -methods[m], m
    return sorted(methods, key=key)


def chunks(ordered, methods, pending=None):
    """about CHUNK_SECONDS each; a method that was started without a result is alone, so that it takes no other with it"""
    chunk, seconds = [], 0.0
    for m in ordered:
        if (pending or {}).get(m, (0, 0))[1]:
            if chunk:
                yield chunk
            yield [m]
            chunk, seconds = [], 0.0
            continue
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
    """runs chunks while the budget lasts; -> {method: (runs waited, starts without a result)} of what has no passed result"""
    start = clock() if start is None else start
    started, passed = set(), set()
    for number, chunk in enumerate(chunks(order(methods, pending), methods, pending)):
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
    left = {}
    for m in methods:
        if m not in passed:
            waited, failed = pending.get(m, (0, 0))
            left[m] = (0, failed + 1) if m in started else (waited + 1, failed)
    return left


def never_started(left):
    return sorted(m for m, (_, failed) in left.items() if not failed)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("trx", nargs="+", help="the trx of the full run")
    p.add_argument("--isolated", help="trx of the job isolated")
    p.add_argument("--pending", help="the list the last run left")
    p.add_argument("--pending-out", required=True)
    p.add_argument("--not-judged-out", required=True)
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
        f.writelines(f"{waited} {failed} {m}\n" for m, (waited, failed) in sorted(left.items()))
    with open(a.not_judged_out, "w", encoding="utf-8", newline="\n") as f:
        f.writelines(m + "\n" for m in never_started(left))
    print(f"{len(methods) - len(left)} of {len(methods)} methods measured alone, {len(left)} left for the next run")
    return 0


if __name__ == "__main__":
    sys.exit(main())
