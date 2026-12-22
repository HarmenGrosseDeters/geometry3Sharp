# Rules for benchmarks and real-data runs

One page. Each rule comes from a mistake we made; where a workflow can check it, the check is in `tools/dispatch_guard.py` (first step of the `plan` job of 13 measurement workflows, a `guard` job in 26 more) or in the summary script, and the text is only the reason. Measured basis: [perf/WORKFLOW_INVENTORY_2026-12.md](../perf/WORKFLOW_INVENTORY_2026-12.md).

| # | Rule | Mistake behind it | Enforced by |
|---|---|---|---|
| 1 | Question first: write the question, the decision it changes and the stop rule before the run. No decision, no run. | Runs whose result changed nothing. | Guard: input `question` is required (at least 20 characters, or the issue with the preregistration). |
| 2 | Pilot first: about 5 models including a canary (a case with a known result). The full set only if the pilot leaves the question open. | A mitered run of 80 models took 1142 runner minutes (4.3 h wall) to learn what 5 models show. | Guard: more than 8 models or the whole list needs `full_reason`; the defaults are 5 models. Canary: `run_canary` where the workflow has it. |
| 3 | Size by question. "Broken or far too slow" needs a handful. A small rate (a few percent) or a regression needs the full set, and `full_reason` says which. | The pilot cannot settle small rates; the full set is not for "is it broken". | Guard: `full_reason`. |
| 4 | Same inputs when comparing: the comparison refuses runs whose model set, parameters, timeout or commit differ. | #2764: two arms ran with `max_tris` 20000 against a baseline of about 5000; 1 of 80 models matched. | Summary script: `compare` refuses (mitered thread, branch `claude/mitered-bench-runtime`); other workflows: to do, see the inventory. |
| 5 | Record commit, inputs and model ids in the output. | Runs that could not be reproduced or compared. | Plan meta file next to the rows (mitered branch); `lib_sha.txt`. |
| 6 | Stop early: no repeats of a case that already failed in its original form; stop an arm once it has broken its kill rule. | 41.5 % of the case time of run 50709943039 gave no result (300 s timeouts, out of memory). | Opt-in `early_stop` (mitered branch). Kill rule: by hand, in the preregistration. |
| 7 | Estimate runner time before dispatch from measured times; balance shards by measured cost, not triangle count (Spearman 0.41). | Shards of equal triangle count differed 10-fold in time. | Guard prints the estimate (measured seconds per case where known); `cost_csv` (mitered branch). |
| 8 | At most two arms at once; look at the queue first. | 27 runs queued on 2026-12-21; the first job started 15 min after the dispatch. | Guard: refuses with more than 1 other run of the same workflow, or (above a pilot) 5 of all measurement workflows, queued, pending or running and dispatched before this one; `queue_override` names a reason. |
| 9 | Reuse a baseline when the inputs match (same commit, models, parameters) instead of re-running it. | Baseline re-runs on every arm. | By hand: name the baseline run id in `question`; rule 4 checks the match. |
| 10 | After each run, report the time spent without a result (timeouts, out of memory, killed shards) as a share of the runner time. Above 20 %, fix the setup before the next run. | 41.5 % on run 50709943039. | By hand until the summary prints it. The 20 % is a chosen limit, not a measured optimum: the one measured run was at 41.5 %, setup alone is 5 to 15 % of a pilot job (1.5 to 3.5 min of 20). |

A pilot may stop a variant only on a clear failure, never on a narrow difference: cautious early stopping saves time without losing good candidates, aggressive stopping discards them ([arXiv 2405.03389](https://arxiv.org/abs/2405.03389)).

The queue check lets a dispatch through when the GitHub API call fails; the job summary then says "queue not checked".

Dispatch order: pilot (5 models, canary) with `question`; read the result; only then `full_reason` and the full set, once, with the shard count from the estimate. Runs go from master (`ref` set explicitly). A dispatch from a branch uses that branch's workflow file, so a branch that has not merged master runs without the guard.
