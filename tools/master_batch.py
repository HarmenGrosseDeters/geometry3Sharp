#!/usr/bin/env python3
"""Batched master CI (owner 2026-11-23, runner load; docs/internal/qa/ci-and-gates.md "Batched master CI").

A merge to master no longer starts its own CI run. ci.yml runs on master every 2 hours (schedule) and on workflow_dispatch; the
scheduled run first asks this script whether there is anything to test:

- the last master run of ci.yml that tested its head (every full-stage job ran to success or failure: linux, linux-b, linux-c and every
  netstandard job (one in a batch, several on a manual run); since 2026-12-08 the tier rule is a step of `linux` (CI audit item 4), so a run's `linux` result covers it; isolated and
  time-rule run on master batches only and may be skipped, as in a tools-only batch; none cancelled or timed out) is found among the
  recent completed runs;
- its head is master's head: nothing new, skip, but only if that run was green (below);
- the changes since then are Markdown only that no test reads (tools/ci_scope.py docs_only): skip, again only if it was green;
- a skip never shows green over a red result (owner 2026-12-23): if the last tested run, or a newer run that did not finish its
  full stage, failed, this script exits 1 and the run of this batch is red (a flake needs a re-run of the failed jobs or a
  dispatch); if the result cannot be told (the run was cancelled, a newer run's jobs cannot be read), the full matrix runs;
- a batch of tool or benchmark changes only runs the full stage with the library suites skipped (`library=false`, the CLI and
  Windows benchmark checks as the diff needs them), like a tools-only PR: the tool tests, benchmark builds and the error bound
  audit of the job linux run on master's head;
- otherwise, and whenever that run cannot be found or the diff fails: the full matrix runs on master's head.

A full run does not repeat tests that already ran on exactly the same tree (owner 2026-12-28): when the merge that made master's head
brought in a commit with the same tree, and the previous master head was already part of that commit, a successful full run of ci.yml on
that commit tested these files; `reused=<its run id>` then skips the net10.0 test legs of `linux` and the tests of `windows-net10`
(time-rule reads that run's trx). Everything else runs.

A red batch is narrowed down to one merge with tools/master_bisect.py.

Prints `full=true|false` and `reason=<text>` for $GITHUB_OUTPUT, and with a full run that follows from a diff the suites it needs
(`library=`, `g3cli=`, `ps1=`, tools/ci_scope.py) and `reused=`; --summary <file> appends a markdown line.

Exit code 1: skipped on a red result.

Usage (in ci.yml, with GH_TOKEN set):
    python3 tools/master_batch.py --repo OWNER/NAME --head <sha> --run-id <this run's id> [--branch master] [--summary <file>]
"""

import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ci_scope  # noqa: E402
import linux_split  # noqa: E402

# how many completed master runs are searched for the last tested one (a day of 2-hourly runs plus dispatches)
MAX_RUNS = 30
TESTED = ("success", "failure")
# the full-stage jobs whose result a tested run must have (not cancelled, not skipped); OPTIONAL may also be skipped (a run with
# library=false); NEWER is required only in runs that have it (runs from before it was added; `tier-rule` is a job of the runs before
# 2026-12-08 and a step of `linux` since, so a newer run has no such job and the entry only keeps the older runs judged as before)
REQUIRED = ("linux", "linux-b", "linux-c", "netstandard")
OPTIONAL = ("isolated", "time-rule")
NEWER = ("tier-rule", "net11", "net11-b", "linux-tools", "linux-packages", "linux-harnesses")
# the events of master runs (a fork PR from a branch named master has head_branch master too)
MASTER_EVENTS = ("schedule", "workflow_dispatch", "push")
# the third value of decide() for a skip over a red result: main() exits 1
RED = {"red": True}


def tested(jobs):
    """True if the run's full stage ran to a result (whatever the outcome): every REQUIRED job (and NEWER, where present) ended
    in success or failure, every OPTIONAL one in success, failure or skipped; nothing cancelled or timed out"""
    by_name = {}
    for j in jobs:
        by_name.setdefault(j.get("name"), []).append(j.get("conclusion"))
    for name in REQUIRED:
        if not by_name.get(name) or any(c not in TESTED for c in by_name[name]):
            return False
    # (the further legs of the net48 job: netstandard-b and -c before 2026-12-25, netstandard-2, ... of a manual run)
    # (and the further legs of linux, linux-d ... since 2026-12-28)
    for name, conclusions in by_name.items():
        if str(name).startswith(("netstandard-", "linux-")) and any(c not in TESTED for c in conclusions):
            return False
    for name in NEWER:
        if any(c not in TESTED for c in by_name.get(name, [])):
            return False
    for name in OPTIONAL:
        if any(c not in TESTED + ("skipped",) for c in by_name.get(name, [])):
            return False
    return True


def job_failed(jobs):
    """True if any job but `scope` failed. A batch that only repeats a red verdict fails in `scope`, so it does not count, and a
    flake of `scope` does not turn a green head red"""
    return any(j.get("name") != "scope" and j.get("conclusion") == "failure" for j in jobs)


def verdict(run, jobs):
    """"green", "red" or "unknown" for a tested run: green only if GitHub says the whole run succeeded"""
    if run.get("conclusion") == "failure" or job_failed(jobs):
        return "red"
    return "green" if run.get("conclusion") == "success" else "unknown"


def decide(head, runs, jobs_of, diff, run_id=None, branch="master"):
    """(full, reason, suites): suites is the scope of the diff (tools/ci_scope.py) for a full run that follows from it, RED for a
    skip over a red result (the caller must fail), else None (a full run then tests everything). runs: the completed ci.yml runs of the branch, newest first (dicts with id, head_sha, head_branch);
    jobs_of(run) -> its jobs; diff(a, b) -> the changed paths between two commits, or None if git cannot tell"""
    last, last_jobs = None, []
    failed_since, unreadable = None, None   # about the runs newer than `last`, which did not finish their full stage
    for run in [r for r in runs if r.get("id") != run_id and r.get("head_branch") == branch and r.get("event", "push") in MASTER_EVENTS][:MAX_RUNS]:
        try:
            jobs = jobs_of(run)
            if tested(jobs):
                last, last_jobs = run, jobs
                break
            if job_failed(jobs):
                failed_since = failed_since or run
        except Exception as e:  # an API error: not this run; the search goes on (and ends in a full run if nothing is found)
            unreadable = unreadable or run
            print(f"jobs of run {run.get('id')}: {e}", file=sys.stderr)
    if last is None:
        return True, f"no master run that tested its head among the last {MAX_RUNS} completed runs: full run", None
    sha = last["head_sha"]
    state = verdict(last, last_jobs)

    def skip(why):
        # (owner 2026-12-23: a run that tests nothing must not show green over a result that is not green)
        red = failed_since or (last if state == "red" else None)
        if red is not None:
            return False, f"{why}, but run {red['id']} failed: this batch fails (re-run its failed jobs, or dispatch ci.yml without batch)", RED
        if state != "green" or unreadable is not None:
            other = unreadable or last
            return True, f"{why}, but the result of run {other['id']} cannot be told: full run", None
        return False, why, None

    if sha == head:
        return skip(f"master's head {head[:10]} was already tested (run {last['id']})")
    paths = diff(sha, head)
    if paths is None:
        return True, f"the diff {sha[:10]}..{head[:10]} failed: full run", None
    if not paths or ci_scope.docs_only(paths):
        return skip(f"since {sha[:10]} (run {last['id']}) only Markdown that no test reads changed ({len(paths)} files)")
    suites = ci_scope.scope(paths)
    if state != "green" or failed_since is not None or unreadable is not None:
        # (re-review N2: the last tested head was red; a tools-only batch without the library suites would turn it green)
        suites = {k: True for k in suites}
        what = "the last tested head was red or not known to be green: everything runs"
    else:
        what = "library" if suites["library"] else "tools and benchmarks only (library suites skipped)"
    return True, f"{len(paths)} files changed since the last tested master head {sha[:10]} (run {last['id']}): {what}", suites


# the event of the runs whose tests a batch may take over: a full run of a PR or a manual one, on the PR's or branch's head
REUSE_EVENTS = ("pull_request", "workflow_dispatch")
# the step of each job that shows that the library tests did run there (a job whose steps were skipped also ends in success)
TEST_STEPS = {"linux": "Test (net10.0)", "windows-net10": "Test the platform-sensitive set"}


def ran_the_tests(jobs):
    """True if every leg of linux (linux_split.JOBS of them: time-rule needs each leg's trx) and of windows-net10 of the run succeeded
    and ran its test step"""
    found, linux_legs = set(), 0
    for j in jobs:
        name = str(j.get("name"))
        kind = "windows-net10" if name.startswith("windows-net10") else "linux" if name == "linux" or (name.startswith("linux-") and name not in NEWER) else None
        if kind is None:
            continue
        if j.get("conclusion") != "success" or not any(
                str(t.get("name")).startswith(TEST_STEPS[kind]) and t.get("conclusion") == "success" for t in j.get("steps") or []):
            return False
        found.add(kind)
        linux_legs += kind == "linux"
    return found == set(TEST_STEPS) and linux_legs == linux_split.JOBS


def git_line(*args):
    p = subprocess.run(["git"] + list(args), capture_output=True, text=True)
    return p.stdout.strip() if p.returncode == 0 else None


def same_tree_parent(head, git=git_line):
    """the commit that head merged in, if it holds exactly head's tree and the old master head was already part of it: a run on it,
    also one that merged it into the master of its time (an ancestor of the old head), tested these files. Else None"""
    first, merged = git("rev-parse", "--verify", "-q", head + "^1"), git("rev-parse", "--verify", "-q", head + "^2")
    if not first or not merged:
        return None
    tree = git("rev-parse", "--verify", "-q", head + "^{tree}")
    if not tree or tree != git("rev-parse", "--verify", "-q", merged + "^{tree}"):
        return None
    return merged if git("merge-base", "--is-ancestor", first, merged) is not None else None


def reused_run(head, runs_of, jobs_of, git=git_line):
    """the id of a successful full run of ci.yml that tested exactly the tree of head, or None. runs_of(sha) -> the runs of ci.yml
    with that head commit"""
    sha = same_tree_parent(head, git)
    if sha is None:
        return None
    try:
        for run in runs_of(sha):
            if (run.get("conclusion") == "success" and run.get("head_sha") == sha and run.get("event") in REUSE_EVENTS
                    and ran_the_tests(jobs_of(run))):
                return run["id"]
    except Exception as e:  # (an API error: nothing to take over, everything runs)
        print(f"looking for a run of {sha}: {e}", file=sys.stderr)
    return None


def gh_json(path):
    out = subprocess.run(["gh", "api", path], check=True, capture_output=True, text=True).stdout
    return json.loads(out)


def git_diff(a, b):
    p = subprocess.run(["git", "diff", "--name-only", "--no-renames", f"{a}..{b}"], capture_output=True, text=True)
    if p.returncode != 0:
        return None
    return [line for line in p.stdout.splitlines() if line.strip()]


def main(argv):
    def arg(name, default=None):
        return argv[argv.index(name) + 1] if name in argv else default

    repo, head, branch = arg("--repo"), arg("--head"), arg("--branch", "master")
    run_id = int(arg("--run-id", "0") or 0)
    try:
        runs = gh_json(f"repos/{repo}/actions/workflows/ci.yml/runs?branch={branch}&status=completed&per_page={MAX_RUNS}")["workflow_runs"]
    except Exception as e:  # (no list: the full run is the safe answer)
        print(f"listing the runs failed: {e}", file=sys.stderr)
        runs = []
    jobs_of = lambda r: gh_json(f"repos/{repo}/actions/runs/{r['id']}/jobs?per_page=100")["jobs"]
    full, reason, suites = decide(head, runs, jobs_of, git_diff, run_id, branch)
    reused = None
    if full:
        reused = reused_run(head, lambda sha: gh_json(f"repos/{repo}/actions/workflows/ci.yml/runs?head_sha={sha}&per_page={MAX_RUNS}")["workflow_runs"], jobs_of)
        if reused:
            reason += f"; run {reused} tested the same tree, its net10.0 and Windows tests are not run again"
    print("full=" + ("true" if full else "false"))
    print("reason=" + reason.replace("\n", " "))
    if reused:
        print(f"reused={reused}")
    for k in ("library", "g3cli", "ps1"):
        if full and suites is not None:
            print(f"{k}={'true' if suites[k] else 'false'}")
    summary = arg("--summary")
    if summary:
        with open(summary, "a", encoding="utf-8") as f:
            f.write(f"### Batched master CI\n{'Full run' if full else 'Red' if suites == RED else 'Skipped'}: {reason}\n")
    if suites == RED:
        print(f"::error::{reason}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
