#!/usr/bin/env python3
"""Dispatch guard of the manual measurement workflows (docs/internal/qa/benchmark-rules.md).

Runs as the first step of the `plan` job. It refuses a dispatch that breaks a rule the workflow can check by itself:

  1. a question: the input `question` names the question, the decision it changes and the stop rule (or an issue with the preregistration);
  2. pilot first: more than PILOT_MODELS models (or "all") need `full_reason`: why the pilot cannot settle the question;
  3. no empty shards: shards <= cases, and a shard gets at least MIN_CASES_PER_SHARD cases unless `full_reason` is given;
  4. the estimated runner time is printed (cases x seconds per case + setup per shard) and goes to the step summary;
  5. queue: at most MAX_SAME other runs of the same workflow and, above a pilot, MAX_TOTAL of all measurement workflows queued or running (counted: runs dispatched before this one),
     unless `queue_override` names a reason.

Everything comes from environment variables (G_*), so the same step serves every workflow. Python 3 standard library only.
"""
import os
import re
import subprocess
import sys

PILOT_MODELS = 8
MIN_CASES_PER_SHARD = 2
MAX_SAME = 1
MAX_TOTAL = 5
MIN_TEXT = 20
SETUP_MIN_PER_SHARD = 3.0          # checkout, .NET setup and build, model fetch: measured 1.5 to 3.5 min per job (inventory 2026-12-21)
# workflows that are not measurements: their runs do not count towards the queue
INFRA = {"ci", "docs", "pages", "coverage", "nightly", "runtime-watch", "determinism", "new-tests-on-base", "tier-rule",
         "native-aot", "z3-pilot", "oracle-index-pilot", "meshing-recheck-tools"}


def csv_len(s):
    return len([x for x in (s or "").replace(" ", ",").split(",") if x.strip()])


def plan_size(env):
    """(models or None for 'all', cases) from G_MODELS (count, 0 = all), G_IDS, G_RANGE (first:last) and the multipliers."""
    ids = len((env.get("G_IDS") or "").replace(",", " ").split())
    rng = env.get("G_RANGE") or ""
    models = None
    if ids:
        models = ids
    elif rng:
        a, _, b = rng.partition(":")
        if b.strip().isdigit():
            models = int(b) - (int(a) if a.strip().isdigit() else 0)
    else:
        c = (env.get("G_MODELS") or "").strip()
        models = int(c) if c.isdigit() and int(c) > 0 else None   # 0 or empty: the whole list
    mult = 1
    for k in ("G_MODES", "G_FRACTIONS", "G_VARIANTS", "G_TOOLS", "G_MODULES", "G_CONFIGS", "G_TRACKS", "G_SETS"):
        n = csv_len(env.get(k)) if k != "G_CONFIGS" else len(env.get(k) or "")
        if n:
            mult *= n
    return models, (None if models is None else models * mult), mult


def check(env, queue=None):
    """Returns (errors, notes). queue: list of (workflow name, status) of the other runs; None: not checked."""
    errors, notes = [], []
    wf = env.get("G_WORKFLOW", "?")
    q = (env.get("G_QUESTION") or "").strip()
    full = (env.get("G_FULL_REASON") or "").strip()
    models, cases, mult = plan_size(env)
    raw = (env.get("G_SHARDS") or "1").strip()
    if not re.fullmatch(r"[0-9]+", raw) or int(raw) < 1:
        return ["shards must be a positive number, got %r" % raw], notes
    shards = int(raw)
    if len(q) < MIN_TEXT and not re.fullmatch(r"#[0-9]+", q):
        errors.append("question: say the question, the decision it changes and the stop rule (or give the issue with the preregistration), at least %d characters" % MIN_TEXT)
    # G_PILOT_RULE=off: a workflow without a model count input (fixed corpus or sample): question and queue only
    pilot = models is not None and models <= PILOT_MODELS
    if env.get("G_PILOT_RULE") == "off":
        pilot = True
        notes.append("no model count input: the pilot rule does not apply; add one before the next full run")
    if not pilot and len(full) < MIN_TEXT:
        errors.append("full_reason: %s models is more than the pilot (%d). Run the pilot first (count %d, with the canary); give full_reason (why the pilot cannot settle the question: a small rate, a regression, a census) for the full set" % ("all" if models is None else models, PILOT_MODELS, PILOT_MODELS))
    if cases is not None:
        if shards > cases:
            errors.append("shards %d is more than the %d cases: empty shards cost %.0f runner minutes of setup" % (shards, cases, SETUP_MIN_PER_SHARD))
        elif cases / shards < MIN_CASES_PER_SHARD and len(full) < MIN_TEXT:
            errors.append("shards %d for %d cases: fewer than %d cases per shard, each shard costs about %.0f minutes of setup" % (shards, cases, MIN_CASES_PER_SHARD, SETUP_MIN_PER_SHARD))
        spc = float(env.get("G_SEC_PER_CASE") or 0)
        setup = shards * SETUP_MIN_PER_SHARD
        if spc:
            notes.append("estimate: %d cases x %.0f s = %.0f runner minutes + %.0f setup (%d shards); wall about %.0f min" % (cases, spc, cases * spc / 60, setup, shards, cases * spc / 60 / shards + SETUP_MIN_PER_SHARD))
        else:
            notes.append("estimate: %d cases, %d shards, %.0f runner minutes of setup; no measured seconds per case for this workflow (set G_SEC_PER_CASE)" % (cases, shards, setup))
    elif env.get("G_PILOT_RULE") != "off":
        notes.append("the whole list: %d shards, at least %.0f runner minutes of setup; see the inventory for the measured cost of a full run" % (shards, shards * SETUP_MIN_PER_SHARD))
    if queue is not None:
        same = sum(1 for n, _ in queue if n == wf)
        total = len(queue)
        # a pilot (at most PILOT_MODELS models) is cheap and is how a question gets settled: only the same-workflow limit holds it back
        small = models is not None and models <= PILOT_MODELS
        if (same > MAX_SAME or (total > MAX_TOTAL and not small)) and len((env.get("G_QUEUE_OVERRIDE") or "").strip()) < MIN_TEXT:
            errors.append("queue: %d other runs of this workflow and %d of all measurement workflows are queued or running (limit %d and, above a pilot, %d). Wait, or give queue_override with the reason" % (same, total, MAX_SAME, MAX_TOTAL))
        else:
            notes.append("queue: %d other runs of this workflow, %d of all measurement workflows" % (same, total))
    return errors, notes


def fetch_queue(env):
    repo, run_id = env.get("GITHUB_REPOSITORY"), str(env.get("GITHUB_RUN_ID", ""))
    out = []
    for status in ("queued", "in_progress", "pending", "waiting"):   # pending: waits for its concurrency group
        r = subprocess.run(["gh", "api", "-X", "GET", "repos/%s/actions/runs" % repo, "-f", "status=" + status, "-f", "per_page=100",
                            "--jq", ".workflow_runs[]|[.id,.path]|@tsv"], capture_output=True, text=True)
        if r.returncode != 0:
            return None
        for line in r.stdout.splitlines():
            rid, path = line.split("\t")
            name = os.path.basename(path)[:-4] if path.endswith(".yml") else path
            # only runs dispatched before this one (run ids grow): of several dispatched together the first ones pass
            if name not in INFRA and (not run_id or int(rid) < int(run_id)):
                out.append((name, status))
    return out


def main():
    env = dict(os.environ)
    queue = fetch_queue(env) if env.get("GITHUB_REPOSITORY") and env.get("GH_TOKEN") else None
    errors, notes = check(env, queue)
    lines = ["### Dispatch guard (docs/internal/qa/benchmark-rules.md)"] + ["- " + n for n in notes] + ["- REFUSED: " + e for e in errors]
    if queue is None:
        lines.append("- queue not checked (no token or the API call failed)")
    text = "\n".join(lines)
    print(text)
    summary = env.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as f:
            f.write(text + "\n")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
