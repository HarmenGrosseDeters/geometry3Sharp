# CI Workflows, Gates, Scheduled Runs & Performance Watch

Back to [QA Hub](README.md) · [docs/internal/QA.md](../QA.md)

---

## 2.8 API compatibility

This is in place since #92: pack validates the public API against 1.0.324. Accepted breaks are listed in
`CompatibilitySuppressions.xml`, and changed results in [UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md).

## 2.8a Gate files (owner 2026-11-17; label and workflow retired 2026-12-05)

A change must not loosen the checks that judge it unnoticed. `tools/gate_files.txt` lists the gate files, one glob with a reason
each: the workflows, the analyzers and their lists (`BannedSymbols.txt`, `DeterministicApis.txt`, `core/ExactCodeAllowList.cs`,
`.editorconfig`, `CompatibilitySuppressions.xml`), the time-rule inputs (`SLOW_BACKLOG.txt`, `tools/*.py`), the mutation configs,
thresholds and test filters, the golden rows and ratchet limits of the 2D mesher, the design notes that tests check against
generators, the rules (`CLAUDE.md`, `AGENTS.md`, `docs/internal/AGENT_WORKFLOW.md`, `docs/internal/REVIEW_CHECKLIST.md`) and the list itself. A
new gate input (a threshold, allow list or baseline file) is added to the list in the PR that introduces it.

The review applies it: `tools/review_triggers.py` names the checklist class 13 "Gate files" for a diff that changes one of
them (glob rules and tests: `tools/gate_check.py`, `tools/test_gate_check.py`, run in the `linux` job). The review says whether
the change keeps, tightens or loosens a check; a loosening, or a change of the rules, is the owner's decision before the merge.

History: from 2026-11-17 a `pull_request_target` workflow (`gate-change.yml`, observe mode) flagged such PRs and asked for the
label `gate-change`. GitHub blocks `pull_request_target` by default in public repositories since 2026-12-02, so the workflow
failed at startup on every PR from then on. The owner retired the workflow and the label on 2026-12-05: in 140 labelled PRs
it caught nothing the review did not, and the label cost a step and often a full-CI re-run per PR.

## 2.12 Scheduled runs: dispatch path and guard (2026-11-13)

GitHub's `schedule` event is unreliable here. Diagnosis from the Actions run lists (2026-11-11/12): the runs are **created** late,
not queued late (`created_at` = `run_started_at`; the runner wait was 3 s to 47 min): `nightly.yml` (cron 02:23 UTC) created
09:36 and 09:57 (+7 h 13 / +7 h 34), `coverage.yml` (03:41) created 11:48 (+8 h 07) and none at all for 2026-11-11,
`mutation.yml` (Monday 03:23) created 11:25 and 11:48 (+8 h). Runner priorities or other cron times do not help against that. So
`nightly.yml` and `coverage.yml` have two starters and run once on their day (`coverage.yml` weekly since 2026-12-03, section 2.16; `mutation.yml` existed until 2026-12-07, see below):

| Workflow | Dispatch (UTC, by the coordinator's scheduled tasks) | Inputs | Cron line (fallback, GitHub runs it late) |
|---|---|---|---|
| `nightly.yml` | 02:30 | none | `23 2 * * *` |
| `coverage.yml` | Mondays 03:45 (the coordinator's scheduled task, weekly since 2026-12-03; it skips when the runner queue is busy) | none (a `ref` makes it a custom run) | `41 3 * * 1` (Mondays, weekly since 2026-12-03) |
| `mutation.yml` (retired 2026-12-07) | none since 2026-11-16 (the dispatch tasks were disabled when #958 moved the schedule into the cron lines) | `shards=all` (manual dispatches only) | `17 19 * * 1-6` (nightly group: `boolean-*`, `arrangement-*`, `rounding-*`) and `17 19 * * 0` (weekly group: the other shards), see tests/mutation/README.md "3.0 process" |

The dispatch is a `workflow_dispatch` on `master` (`actions_run_trigger run_workflow` with `ref: master` and the inputs above, or
`gh workflow run <file> --ref master -f shards=all`). The first job of `nightly.yml` and `coverage.yml`, `guard` (`tools/schedule_guard.py`, tests
in `tools/test_schedule_guard.py`, run by `ci.yml`), skips the whole workflow when an earlier plain daily run of the same workflow
is queued or running today (UTC date), or already succeeded. Rules:

- Only `schedule` and a plain `workflow_dispatch` on the default branch can be skipped. Pull requests and runs on other branches never are,
  and such runs do not count for the day either.
- A dispatch with other inputs is a **custom run**, never skipped and never counted as the day's run: `coverage.yml` with a `ref`. The guard step is then named `Schedule guard [custom]`, which the guard reads
  from the jobs API (the runs API does not list inputs).
- `force: true` (input of all three) runs although the day is taken.
- A run counts as the day's run only if its work ran: it is queued or running, or it succeeded **and** a job other than
  `guard` / `changes` concluded success. A run that the guard skipped is green too, but its work jobs are skipped, so it blocks
  no retry. A failed or cancelled run does not count: the next starter runs again.
- "Today" is the UTC date of the run's own creation. "Earlier" is the smaller run id, so when the dispatch and the late cron are
  created together exactly one of them runs. Only runs of the default branch are looked at, one request per event, so 100 PR
  runs cannot push the earlier daily run out of the page. The guard is not keyed on the master SHA: master moves during the day,
  and a late cron must not run the day a second time on a newer commit.
- A live earlier run counts only once its guard step is listed in the jobs API: a queued run has no steps, so a custom run
  (`shards=...`, `ref=...`) cannot be told from a plain one yet. Such a run does not cause a skip: a double run of the day is
  acceptable, a lost day is not.
- A `schedule` payload has no `repository`, so `github.event.repository.default_branch` is empty there; the workflows fall back to
  `master`, and the guard treats an empty default branch as unknown and never gives a schedule run a branch verdict (a schedule
  runs on the default branch only).
- It fails open: when the API cannot be read or answers anything unexpected (any exception), the run goes ahead.
- Known gap, retry by hand: when the only running starter is cancelled or fails after the other one was skipped, nothing
  retries by itself. Dispatch the workflow again (`force` is not needed: the failed or cancelled run does not count).
- `coverage.yml` looks for the previous `gate-result` in the last 60 master runs (a guard-skipped run has none).
- Master CI runs: `ci.yml` has one concurrency group per ref without cancel-in-progress (2026-11-15: master runs queue; GitHub keeps the
  run under way and the newest pending one, so a burst of merges skips the middle commits' runs, cancelled as pending). A regression of
  such a commit shows at a later commit: when a master run is red, bisect over the commits since the last green run.

**Why the scheduled `mutation.yml` runs ended cancelled (diagnosis 2026-11-17, run and job data of the three `schedule` runs; no current code cause):**

| Run | Created (UTC) | Result | Cause |
|---|---|---|---|
| 41436698451 (2026-11-02) | 11:25 (cron 03:23 Mon, +8 h) | 9 jobs green, 2 cancelled | job timeouts: `The job has exceeded the maximum execution time of 5h50m0s` (`timeout-minutes: 350` of `exact-mesh`) of the two then unsplit shards `rounding` and `envelope`. Both were split afterwards (8381db07, 2e1a81f1 on 11-08, then 89586db5 on 11-10 and 7cd56d64 on 11-15: now `rounding-1..13`, `envelope-1..4`; the single configs no longer exist), so this limit no longer applies as it did |
| 42611917701 (2026-11-09) | 11:48 (cron 03:23 Mon, +8 h) | 2 green, 20 cancelled at 12:37:50 to 12:38:10 | annotation `The run was canceled by @HarmenGrosseDeters.`: cancelled from a session on the owner's account (most likely a coordinator action, sessions use the owner's token); not a workflow defect |
| 44003452066 (2026-11-17) | 02:30 (cron 19:17 Mon of 11-16, +7 h 13) | 3 green, 22 cancelled at 03:51:25 to 03:51:54 | same annotation: the coordinator cancelled it with the owner's approval (a run on the older sha 2172017a, 15 commits behind; boolean-1 and boolean-2 had finished, 13 rounding jobs were waiting for runners) to free the runners for the 3.0 gate dispatch 44013112256, created 8 s later (03:51:33); an approved one-off, not a defect |

- Past defect, fixed: at 722b7f99 and aa514cb6 the concurrency group was `mutation-${{ github.ref }}` with `cancel-in-progress: true`, so
  the late cron runs cancelled the day's dispatch runs: 41395763685 at 11:26:21 on 11-02 and 42567558219 at 11:48:44 on 11-09
  (annotation `Canceling since a higher priority waiting request for mutation-refs/heads/master exists`). Fixed in 8f0c5c8e
  (a group per kind of run, cancel only for pull requests).
- Excluded as a current cause: concurrency (the scheduled run is in group `mutation-schedule`, the dispatch in
  `mutation-workflow_dispatch`, and `cancel-in-progress` is only true for pull requests, so neither cancels the other), the guard
  (`changes` ran its steps to success and the shards started: no earlier plain run existed that day, because `mutation.yml` has no
  dispatcher since 2026-11-16, see below), and a runner limit (all cancelled jobs had started or were queued; none ended with a
  runner error).
- Dispatcher status: the coordinator's tasks "Dispatch nightly mutation run" and "Dispatch Monday mutation run" were disabled on
  2026-11-16 when #958 moved the schedule into the cron lines of the workflow (the coordinator disabled them). The cron lines (GitHub
  runs them 7 to 8 h late or not at all) are the only starter of `mutation.yml` now; manual `shards=all` dispatches remain possible.
  The dispatch rows above for `nightly.yml` and `coverage.yml` still apply.
- Until 2026-11-16 the cron line was Monday only, so there was one schedule run per week; the Mon-Sat nightly lines were added on
  2026-11-16 (8f0c5c8e), so 44003452066 is the first run of the new lines and says nothing yet about the other days.
- Not built: no guard or workflow change fixes a manual cancel. (1) A policy for late cron runs (eg the guard
  skips a `schedule` run created more than N hours after its cron time) is not built: late cron runs stay as they are,
  since the cron lines are the only starter of `mutation.yml` (owner 2026-11-17). (2) A watch item, not a change: the slowest shards stay
  well under `timeout-minutes: 350` (watch any shard near 350 min).

**Measurement (2026-11-15, Actions run history, UTC; all times from `created_at`):**

| Workflow | Starter | Planned | Created | Delay |
|---|---|---|---|---|
| `nightly.yml` | cron, 11-13 | 02:23 | 09:43:42 | +7 h 20 min |
| `nightly.yml` | cron, 11-14 | 02:23 | 09:06:24 (guard skipped it: 15 s, work jobs skipped) | +6 h 43 min |
| `nightly.yml` | dispatch, 11-14 | 02:27 | 02:27:54 | +1 min |
| `nightly.yml` | dispatch, 11-15 | 02:27 | 03:27:38 | +1 h 01 min (cause not visible in the history) |
| `coverage.yml` | cron, 11-13 | 03:41 | 11:30:11 | +7 h 49 min |
| `coverage.yml` | cron, 11-14 | 03:41 | 10:53:36 (ran 15 min: the dispatch run of that day had failed, so it did not count) | +7 h 12 min |
| `coverage.yml` | dispatch, 11-14 | 03:45 | 03:46:11 | +1 min |
| `coverage.yml` | dispatch, 11-15 | 03:45 | 03:45:47 | +1 min |
| `mutation.yml` | dispatch, 11-14 | 01:20 | 01:21:18 | +1 min |

- The cron lines are still 6.7 to 7.8 hours late (no cron run of 2026-11-15 existed at 07:56 UTC, 5.5 h after the nightly's
  02:23): the diagnosis holds. The dispatch is on time to within about a minute, except one nightly dispatch an hour late.
- The guard did its job: the nightly cron run of 11-14 is green with all work jobs skipped, 15 s; the coverage cron of 11-14
  ran because the earlier run of the day had failed (as designed).
- Not on the schedule: `mutation.yml` was dispatched on 11-14 at 03:15 (green, 1 h 53 min) and 04:45 (cancelled after 25 min), and on
  11-15 at 03:27 (cancelled after 3 min); a 01:20 run exists only for 11-14 (cancelled after 35 min). Why they were cancelled is not
  visible in the history. The only complete dispatch run since the cap of 6 took 1 h 53 min, so the estimate of about 17 h
  for a full run of all 46 shards (45 mesh shards plus the arithmetic job since #1006) was not confirmed or refuted by the 11-15 data. Since 2026-11-17 one full run exists, which does not settle it either (shards run at most 6 at a time and 5 failed): master run 44013112256 (dispatched 03:51 UTC, the Exact Boolean 3.0 gate), 35 shards green, 5 red.
- `coverage.yml` ended red in every scheduled and dispatched run from 11-12 to 11-15 (the pull_request runs were green) (the changed-line gate, a separate matter); green on 11-16 (the 06:52 UTC dispatch and the 12:01 UTC cron run, after #959); red again on 11-17 (dispatch 03:47 UTC and cron 12:25 UTC, job `gate`, step "Changed-line coverage").
- Queue wait of PR CI jobs (`created_at` to `started_at`) before the runner relief (13 Nov afternoon, one mutation PR run and one master
  run in progress): `linux` 93 min, `isolated` 103 min, `netstandard-b` 67 min, `scope` 1 to 11 min. After the cap of 6, the
  cancelling master group and the draft skip (15 Nov morning, two PR runs): `linux` 11 and 16 min, `isolated` 0.3 and 4.6 min,
  `netstandard-b` 11.5 min, `scope` 0.1 and 16 min, `time-rule` 0.02 and 4.4 min. About a sixth to a tenth of the former wait, still
  not zero on a morning with several PR runs at once; two runs are a sample, not a statistic.

## 2.13 Hang diagnosis of the Windows net48 shards (#824)

`netstandard-b` (then the whole rest of the suite) hung twice on 2026-11-13 (#761, #820) until the 60-minute job timeout, without output and without a
trx, so no test was named. The net48 test steps (every shard and the Clipper2 package run) now run `dotnet test --blame
--blame-hang --blame-hang-timeout 10m --blame-hang-dump-type mini`:

- a test that runs 10 minutes (the suite's limit is 5 s, 10 s with the `Slow` tag) hangs the test host: vstest kills it and
  writes a mini dump (`*_hangdump*.dmp`) next to `Sequence_<guid>.xml` (the tests that started, `Completed="True"` once finished)
  into `test-results/`, which the `if: always()` artifact step uploads (`netstandard-results`, `netstandard-b-results`, `netstandard-c-results`);
- no ProcDump is needed: a forced hang on `windows-latest` (a test that sleeps forever, net48, `--blame-hang-timeout 1m`, run 43482696511 of
  a probe branch, 2026-11-13) gave the same result with and without ProcDump (Chocolatey, `PROCDUMP_PATH`): the log says "The test running
  when the crash occurred: <test>", and `probe.trx`, `Sequence_<guid>.xml` (305 bytes) and `testhost.net48_<pid>_<time>_hangdump.dmp` (2 MB)
  are in the results directory. The step exits 1, so the job fails and the summary step runs. The timeout is an inactivity time (no
  test finished for that long), not a limit per test;
- the step `Blame summary` (`tools/blame_summary.py`, run when a step failed or the job was cancelled) lists the tests of the
  sequence files that did not complete in the job summary: the hang is in one of them (usually the last);
- `--blame` also names the running test when the test host crashes. The trx of a healthy run is the same as before.

## 2.14 Two-stage PR CI and batched master CI (owner 2026-11-23)

Runner load: about 9,000 runner-minutes a day on GitHub-hosted runners (public repository, about 20 parallel jobs), queues of 45
minutes and more. Mutation runs were 44 % (almost all on PRs, many on PRs that touch no exact code; their new rule is in
[mutation-and-coverage.md](mutation-and-coverage.md) 2.2), CI 27 %: every push to a ready PR ran the whole matrix, and every
merge a full master run. Self-hosted runners stay forbidden (fork PRs could run code on them).

**Quick stage** (job `quick` of `ci.yml`, every event of a ready PR while the full stage does not run): builds the library for
net10.0 and netstandard2.0 and the net10.0 test project (compile errors in either target), and runs the net10.0 tests of the
changed areas without `Slow` and `Nightly`. `tools/ci_scope.py --quick` picks them: the test classes of a changed test file; for a
changed library file the classes of the test files that name one of its own types (the types whose names the file name starts
with or that start with it, e.g. `partial class MeshRoundingRepair` in `MeshRoundingRepairIncremental.cs`); for the library files that use one
of those types (one level, at most `MAX_LIBRARY_USERS` such files) the test classes named after their types, or else the classes
of the test files that name them (2026-12-23, #3467: a change to `PointCloudNormals` did not run `PointCloudSurface`'s tests);
the job `quick` skips that step for a file whose types more than `MAX_CLASSES` test files use (owner 2026-12-27: a changed
comment in such a file selected 187 classes and ran out of time; `windows-net10` and the net48 leg keep the step);
`DocExamplesTests` for
`docs/examples` and `docs/OPERATIONS.md`; and a smoke set (`SMOKE`) of fast core classes for every library change. A change too
broad to map (the test harness, a csproj or other build setting, a type that more than `MAX_CLASSES` test files use) runs the
smoke set and the classes whose names start with the changed types (from 8 letters on also without their `Mesh`, so `RobustRepair...Tests` for `MeshRobustRepair`), and the job summary says "Broad change: smoke set only".
Tools, benchmarks and docs the tests do not read build only; the add-on and the other test projects run in the full stage only.
The quick stage is a signal; it can miss a test, the full stage cannot.

**net48 builds in quick** (owner 2026-12-06, after #2270 broke the net48 build of `BooleanComparison` behind a green quick check): the job also builds, for net48, every net48-capable project the PR changes. `tools/ci_scope.py --net48-builds` reads the csproj files (a `TargetFrameworks` element that lists `net48` and whose condition a property can switch on on Linux, `BenchNet48` or `TestNet48`; a Windows-only condition does not count) and maps the changed `.cs`, `.csproj`, `.props` and `.targets` files to the projects: under the project's directory, a source it links, a project it references, the props it imports and the sources next to them, a root build file selects all. The library and the two test projects stay with the job `netstandard`; nothing is built when no such project changed (a README or a script builds nothing). `quick` does not run in the full stage, so the job `netstandard` (PR leg) runs the same selection and build, and the build is part of the gate `full-ci`; `test_ci_scope.py` pins the step in both jobs.

**Full stage**: `linux` (all net10.0 tests in seven jobs `linux`, `linux-b` ... `linux-g`, section 2.18), `linux-packages` (tier rule, CLI and add-on suites, pack, smoke tests), `linux-harnesses` (fuzz harnesses, tool tests, print preparation demo), `linux-tools` (benchmark steps),
`netstandard` (net48 against netstandard2.0; on a PR and a batched master run one leg with the build and a platform set, on a PR
also the changed test classes; on a manual run and a tag the full suite in several legs, section 2.16), `windows-net10` (2.15), `isolated` and `time-rule` (master batches, manual runs and tags only since 2026-12-08, 2.19), the tier rule (a step of `linux-packages`, 2.19; `tier-rule.yml` stays for a manual run), `new-tests-on-base` and `determinism` (reusable workflows that `ci.yml` calls
in the PR's context: `new-tests-on-base.yml` with the label `bugfix`, `determinism.yml` when the PR changes what it runs, `tools/ci_scope.py`
`DETERMINISM_PATHS`; neither has a `pull_request` trigger of its own any more). On a PR it runs only while the PR has the label
`full-ci`. A push removes the label (owner 2026-12-21): the push runs `quick`, the new head has no green `full-ci`, and setting
the label again asks for a full run on it. Reason: full runs cancelled by the next push used 2,879 of 14,237 CI job minutes
(20 %) in 3.5 days. When the full stage starts on a PR, the job `scope` sets `full-ci` to pending on the head at once (so a re-run on a
green head, eg after setting `bugfix`, never shows the old green while it runs). Note that `determinism` now gates: for a PR that
changes its paths (the harness, the reach tool, the doc examples, the core math benchmark) its legs, including the arm64 runners
(`ubuntu-24.04-arm`, `windows-11-arm`), must pass for `full-ci` to be green; before, it was informational. A leg that fails for
runner capacity rather than for a difference needs a re-run of the failed jobs.

- The coordinator sets `full-ci` (like `bugfix`) when the PR is ready to merge. The `labeled` event starts the full stage on the
  current head; a later push removes the label, so it is set again for the new head (once it is gone: setting a label that is
  still on starts nothing; a push to a draft keeps it, and `ready_for_review` then runs the full stage).
- Setting `bugfix` re-runs it (so `new-tests-on-base` then requires a failing test). Any other label (`mutation`,
  `documentation`, ...) starts a run in a concurrency group of its own whose jobs are all skipped: it cancels nothing and posts no
  status (the gate is the status, not the job checks; its skipped job checks stand next to the real ones of the same head).
  Still, set `bugfix` before `full-ci` when it is known, to save a full run. Removing a label starts nothing.
- When the full stage runs, `quick` is skipped (the full stage covers it).

**Merge gate**: the commit status `full-ci` on the PR's head, posted by the job `full-ci-status` (`statuses: write`, `if:
!cancelled()`: a run that a newer one cancelled posts nothing): pending ("label full-ci not set") without the label; success only
if `linux` (all jobs: `needs.linux.result` is the worst of them), `linux-packages` (it includes the tier rule), `linux-harnesses`, `linux-tools`, `netstandard` and `windows-net10` passed, `new-tests-on-base` passed when the PR has the label `bugfix` (else passed or skipped) and `isolated`, `time-rule` and `determinism` passed or were
skipped (never run on a PR, 2.19; `determinism` only for a PR that changes what it runs); failure otherwise. A new push has no status until
its own run ends, so an old green never stands for a new head. A PR of Markdown only that no test reads never runs `ci.yml`
(its `paths`; the Markdown that the tests or the tier rule read, `tools/ci_scope.py` `CI_MARKDOWN`, is in them: the Markdown files
of `SHARED` and `docs/guides/**`, kept equal by `test_ci_scope.py`), so `docs.yml` posts `full-ci` for it: success when the docs
check passed, failure when it failed (`tools/ci_scope.py --docs-only`). The merge rule: `full-ci` green on the final head. A fork
PR's token cannot write statuses: the job warns, and such a PR needs the owner's check of the jobs and an admin merge (bypass).

Limits of the gate (review of #1469):
- The status is posted for the head, but the tests ran on the merge commit with the base of that time. A merge to master after
  that is not re-tested on the PR ("require branches to be up to date" would close this at the cost of a full run per merge);
  the batched master run catches the combination.
- A same-repository PR could post `full-ci` itself from a changed workflow or `tools/ci_scope.py`: such a PR changes gate files,
  so its review names checklist class 13 and the owner decides on exactly that (a review rule, not enforced by CI).
- `.md` is matched case-sensitively, like GitHub's path filter: a `README.MD` is not Markdown for either, so it runs CI.
- GitHub disables scheduled workflows of a repository after 60 days without activity; then the batched master run stops until
  it is re-enabled (Actions tab).

**Branch protection (the owner's setting; this PR changes no repository setting).** Settings > Branches > rule for `master` (or a
ruleset): "Require status checks to pass before merging" with the single required check `full-ci` (a commit status, source:
any). Remove the old job names (`linux`, `netstandard`, `netstandard-b`, `isolated`, `time-rule`) if they are required now: they
are skipped on every push without the label, and a skipped check counts as passed. Not `quick` (a docs-only PR has none, and the
full stage covers it), not `new-tests-on-base`, `determinism` (all in `full-ci` now). "Require branches to be up to
date" stays off (it would re-run the full stage after every merge to master).

**Batched master CI**: no run per merge. `ci.yml` runs on master every 2 hours (`schedule`, `41 */2 * * *` UTC) and on
`workflow_dispatch` (see "Starting the batch"); tags run as before. The scheduled run asks `tools/master_batch.py` first. It finds the last master run that
tested its head among the last 30 completed master runs (events schedule, workflow_dispatch, push: a fork PR from a branch named
master does not count): every full-stage job ran to a result, success or failure (every `linux` job, `linux-packages`, `linux-harnesses`, `linux-tools`, every `netstandard` leg, and
`tier-rule` where an older run has it; `isolated` and `time-rule` may also be skipped; none cancelled or timed out). It skips when
that run's head is master's head, or when only Markdown that no test reads changed since then (`docs_only`). A batch of tool or
benchmark changes only runs the full stage with the library suites skipped (the suites from `tools/ci_scope.py` on the diff), so
the tool tests, the benchmark builds and the error bound audit of `linux` run on master's head. Everything else runs the full
matrix, and so does a run that finds no tested run or whose diff fails. A red run on an unchanged head is not repeated, and the
batch that skips it **fails** instead of showing green (owner 2026-12-23; also when only Markdown changed since, or when a newer
run failed a job but did not finish its full stage): a flake needs "Re-run failed jobs" or a dispatch without `batch`. A batch
skips green only after a run that GitHub reports as successful; if that cannot be told (cancelled, jobs unreadable), it runs
the full matrix. When the last tested head was red, the next batch runs every suite, also for a batch of
tool changes only, so a red library state cannot turn green without the library tests. The nightly, coverage and runtime-watch
workflows are unchanged.

**A tree that was already tested** (owner 2026-12-28). A merge train lands with the tree that its `full-ci` run tested when master did
not move in between. A full batch checks this (`master_batch.py` `reused_run`): master's head is a merge, the merged commit holds
exactly the head's tree, the previous master head is an ancestor of it, and a successful PR or manual run of `ci.yml` on that
commit ran the test step of all seven `linux` jobs and of `windows-net10`. Then the batch skips those test steps (their jobs end
green at once) and `time-rule` reads the trx of that run, which is why a PR run uploads them too. Everything else still runs:
`linux-packages`, `linux-harnesses`, `linux-tools`, `netstandard`, `isolated`, `time-rule` and `net11`.

**The time rule's re-run is spread over runs** (owner 2026-12-28). The tests that `time-rule` runs again alone did not fit into its
45 minutes. `tools/time_rule_rerun.py` runs them in chunks, starts none after 38 minutes and keeps the rest as the artifact
`time-rule-pending`. The next master run takes the longest waiting first. A test not started yet is listed as not judged, so a new
violation can be reported a run or two late. A test started without a result (failed or cut off), and every test when the re-run
step itself fails, stays judged on its full-run time.

**Starting the batch** (owner 2026-12-22). GitHub drops most scheduled runs of this repository (1 to 4 created a day instead of
12), so a scheduled task starts `ci.yml` on master every 3 hours with `batch: true`
(`gh workflow run ci.yml --ref master -f batch=true`). A batch dispatch decides like the scheduled run and posts no status; the
cron line stays as fallback. Master runs queue, and the later one skips a head that was already tested. A dispatch without
`batch` runs everything.

**Cancelling** (owner 2026-12-22). A new push cancels the PR's run under way, and so does closing or merging the PR (the `closed`
event: all jobs skipped). A new push never cancels a master run under way. GitHub keeps only the newest waiting run of
a branch, though, so a batch dispatch can replace a manual full run that is still waiting on master.

**A red batch** (several merges in one run): `tools/master_bisect.py --good <last green head> --bad <red head> --list` lists the
merges; `--filter "<the failing tests from the run's log>"` bisects them locally over the first-parent history (`git bisect
--first-parent` with `dotnet test ... -f net10.0 --filter`; `--cmd` takes any other check, e.g. the net48 build, chained with
`&&`), about log2(merges)
builds and no runner minutes, and names the first bad merge. A failure that shows only on the Windows net48 shards and cannot be
reproduced locally: make a branch at the middle merge, `gh workflow run ci.yml --ref <branch>`, and halve by hand (each step
one full run). The bad merge gets a fix PR (with `bugfix`), a revert only for a real defect that cannot wait.

## 2.15 The Windows net10.0 leg (owner 2026-11-27)

`QuadRemesherCrossingTests` gear/18 failed in a local Windows net10.0 run and passed in CI (#1713). The Windows jobs of CI
(`netstandard`, `netstandard-b`) run .NET Framework, whose libm is again a different one, so a result that depended on the
Windows CRT's `Math.Sin / Cos / Atan2` was not tested anywhere. The owner chose a filtered leg (proposal C of the diagnosis)
over the whole net10.0 suite on Windows: about 30-40 min wall time, 60-80 billed minutes per run.

- Job `windows-net10` of `ci.yml`, on `windows-latest`, in the full stage only: label `full-ci`, master batches,
  `workflow_dispatch` and tags; not in `quick`, not on a draft. Like the `netstandard` jobs it starts on every full run (a fixed
  check name) and skips its steps when no library test is in scope (a tools-only change or batch).
- Builds the library and the test project for net10.0, and tests with `tools/ci_scope.py --platform`. That is the selection of the
  quick stage (the changed areas; none for a run that is not a PR) plus a fixed platform-sensitive set (`PLATFORM_PREFIXES`:
  `Quad*`, `CrossField*`, `PureQuad*`, `QuadFixtureInput*`, `CoreMath*`), without Slow and Nightly. PositionField and IntegrableFrames
  have no test class of their own: the Quad* classes and PureQuadTests test them.
- A selection runs in as many legs as it needs (owner 2026-12-28): at most `LEG_SECONDS` (3,000 s) of expected test time per leg,
  and a filter of at most `MAX_WINDOWS_FILTER_CHARS`. Classes are packed by their time on Windows without Slow tests
  (`tools/windows_times.json`, refreshed with `tools/windows_times.py` from a run of `windows-full.yml`); the fixed set is in the
  first leg. No class is dropped: a leg that does not match the selection, or a selection that no number of legs holds, fails.
- Before, two legs split by name above 150 classes: one of 147 classes ran past 30 minutes, and a selection too long for one
  command line fell back to a smoke set and stayed green (13 of 361 classes ran in one batch).
- `full-ci-status` needs it: the merge gate `full-ci` is green only with every leg of `windows-net10` passed.
- The PR leg of `netstandard` splits by the same rule into `netstandard`, `netstandard-2`, ...; the first also runs the Clipper2
  tests, benchmark smoke runs and net48 builds. net48 takes about twice as long and has twice the time limit.
- Budget: 5-8 min wall time, 10-16 billed minutes (Windows minutes count twice). The measured run is in the PR that added the job.

### The whole suite on Windows by hand (owner 2026-12-21: manual test workflows)

The Windows leg of a PR runs a selection. `windows-full.yml` runs every net10.0 test class (without Nightly) on Windows in the
seven shards of `linux` (three at a time). It starts by hand only and sets
no status. Its job `complete` fails when a class of the full test list is in none of the trx files (`tools/ran_classes.py`).

## 2.16 Cost audit: net48 on pull requests, weekly coverage (owner 2026-12-03)

A 30-day audit of the runner hours (owner 2026-12-03, after the mutation decision of the same day,
[mutation-and-coverage.md](mutation-and-coverage.md) 2.2):

- The Windows net48 jobs (`netstandard` and `netstandard-b`, the whole net48 suite on every full-stage PR run) cost 2,128 of
  3,930 runner hours a month, 54 % of `ci.yml`.
- They had 187 failed jobs and found one real library defect, a parallel race (#882).
- Their real catches were mostly platform differences in a PR's own new tests (net48 number formatting, APIs missing on .NET
  Framework, libm), plus flaky timing tests.
- `coverage.yml` was red on every scheduled day: it lists the uncovered lines of merged PRs, which nobody cleared.

**net48 on a pull request** (job `netstandard` of `ci.yml`, full stage, label `full-ci`): one leg instead of the a/b pair, check
name `netstandard`. It builds the net48 test project (the missing APIs fail there) and runs `tools/ci_scope.py --net48 pr`:

- the net48 tests of the changed test classes (owner 2026-12-28; before that the whole `--quick` selection): the test files and test helpers that the PR changes, not the tests of changed library types;
- a fixed platform set, `NET48_PLATFORM_PREFIXES` (class-name prefixes, about 270 test methods; a prefix also matches test methods of that name in other classes, eg `Determinism_*`): formatting and locale
  (`LocaleIndependence*`, `WriterCulture*`, `WriterFixedFormat*`, `WriterNonFinite*`, `SimpleQuadMeshObjCulture*`,
  `TextWriterRoundTrip*`, `STLReaderDouble*`), libm and CoreMath (`CoreMath*`, `QuadPipelineCoreMath*`,
  `TerrainSlopePlatformLibm*`, `SolidAnglePlatformIndependence*`, `ExactMeshBooleanTestsAntipodalLibmPerturbation*`), casts and
  bit patterns (`SaturatingCast*`, `ExactPoint3ShardBits*`, `KernelPortableBranch*`), and determinism (`Determinism*`,
  `ParallelOrderDeterminism*`, `ExactBooleanDeterminism*`);
- without `Nightly` (Slow included, as in the rest of the full tier); then the Clipper2 net48 suite and the benchmark steps of
  the former shard a.

The analyzer tests (`ExactCodeAnalyzerTests`, `DeterminismScopeAnalyzerTests`, `DeterminismStage1ObligationTests`) are net10.0
only (the test csproj), so `linux` runs them. One job, not two: the selection is minutes of tests, and a second Windows job would
pay its setup and build again. `test_ci_scope.py` checks that every prefix names a class that net48 compiles. A selection that does not fit into one filter runs in more legs (2.15); no class is replaced or dropped.

### The daily net48 run (owner 2026-12-25)

**Batched master runs** build the net48 test project and run the platform set in the one leg `netstandard` (with the Clipper2 and
benchmark steps), no changed classes. **The full net48 suite** runs once a day in `nightly.yml` (jobs `net48 i/n`), and on manual runs
and tags of `ci.yml` (legs `netstandard`, `netstandard-2`, ...). Why: in three fixed shards it reached the 60-minute job timeout
(no complete green master run from 2026-12-24), and it cost about 22 runner hours a day.

**The split** is `tools/net48_split.py`: the test classes of the project, packed largest first into jobs of about 9,000 summed
seconds (about 40 minutes) with the seconds of `tools/net48_times.json`; a class that is not listed counts 2 s. The number of
jobs follows the total (at most 8). Every job but the last names its classes, the last takes everything else, so each test runs
exactly once (`test_net48_split.py`). The filter goes into a runsettings file: a command line cannot hold it. Refresh the table
from the daily run's reports with `net48_split.py times *.trx` when the jobs drift apart.

**Seeing a failure.** While the daily run is not green (failed, cancelled, timed out or without a plan) the job `net48-report`
keeps one issue with the label `net48-daily` open, and closes it on the next green run.

**What this loosens:** a failure that only net48 shows can reach master and be found up to a day later, among all merges since the
last green daily run; narrow it down with `tools/master_bisect.py`, or a manual run of `ci.yml` on a head.

**Expected saving.** A full-stage PR run took a median of 29 min (`netstandard`) plus 37 min (`netstandard-b`) of Windows job
time (20 sampled runs, 2026-11-24 to 12-03); `windows-net10`, a build plus a filtered set of the same kind, takes a median of
4 min. The PR leg is estimated at 6-10 min, so about 55-60 of 66 minutes per full PR run, roughly 85 % of the PR share of the
2,128 hours. The master share (about two batches a day) is unchanged. To be confirmed on the first PRs.

**`coverage.yml` weekly**: the cron is `41 3 * * 1` (Mondays 03:41 UTC, 04:41 Berlin in winter, 05:41 in summer; not on the
hour). The gate is unchanged (report and fail on the uncovered changed lines) over a week of changes: the base is the last
evaluated master run (its `gate-result`, kept 90 days, found among the last 60 master runs), else the master of 7 days ago (it
was 24 hours, which assumed the daily run). [mutation-and-coverage.md](mutation-and-coverage.md) 2.6. A coordinator task that
dispatches `coverage.yml` daily (2.12) must move to Mondays as well; the schedule guard keeps one run per day, not per week.

## Nightly failures become issues (owner 2026-12-21)

Four red nights in a row went unnoticed, so the plain daily run of `nightly.yml` on master files its failures (`tools/nightly_issues.py`):

- A failing seed is run again first (`G3_NIGHTLY_REPLAY`, `NightlyReplay` in the test project). A seed that passes then is logged and not filed. A failure that could not be replayed (no seed, a cut-off replay, over the limit) is filed and marked "not replayed", and so is a run that did not finish its tests.
- One issue per class (test, operation and message without numbers), label `nightly-failure`, at most 5 seeds each. At most 5 new issues a night; the other classes go into one summary issue. A class closed as "not planned" is not filed again.
- Each night up to 10 new seeds and up to 20 seeds of the open issues run again, whole issues, another one first each day. An issue whose seeds all pass is closed with the commit. A seed counts as passing only if its case ran. The base seed and the current generator rebuild the case, so a change of the generator can also make a seed pass.
- The job `report` has `issues: write` and nothing else. Seeds are read only from the workflow's own issues and comments.

## 2.17 The .NET 11 leg (owner 2026-12-07, #2261)

.NET 11 (a standard-term release) changed two runtime specifications the library met: `BigInteger` to `double` is correctly
rounded (it truncated on .NET 10 and .NET Framework 4.8), and `Math.Round` with digits. Since PR 1 of #2261 the library converts
with its own `ExactPoint3.ToDoubleNearest` on every runtime, so its results do not depend on the runtime's conversion; this leg
checks that on .NET 11 itself. The owner chose option A of the scope comment on #2261: the leg runs where the full net48 suite runs.

- Job `net11` of `ci.yml`, in two legs `net11` and `net11-b` with complementary test filters (`tools/ci_scope.py --net11`,
  2026-12-27: one job no longer fitted into its 75 minutes; the CLI, Clipper2 and pack steps run in `net11`): master batches, `workflow_dispatch` and tags; not in a PR's full stage (`full-ci`), not in `quick`. It
  removes the repository's SDK 10 pin (`global.json`, #2346) and installs SDK 11: the library builds with it (the analyzers G3E / G3D
  on the new compiler) and `dotnet pack` validates the API. `DOTNET_ROLL_FORWARD=LatestMajor` runs the net10.0 test assemblies
  (`geometry3Sharp.Tests` without Nightly, `g3cli.Tests`, `geometry3Sharp.Clipper2.Tests`) on .NET 11, although the image also has a
  .NET 10 runtime; `G3_EXPECT_RUNTIME_MAJOR=11` makes `ToolchainPinTests` fail if they ran on another. No net11.0 target (PR 3 of
  #2261, optional, benchmark-gated).
- `tools/master_batch.py` lists `net11` and `net11-b` in `NEWER`: a tested master run has it ended (runs from before it have none), and its failure
  makes the batch red. A .NET 11-only failure therefore shows first on master: narrow it down as in 2.14 ("A red batch").
- Job `linux-net11` of `determinism.yml`: the net10.0 harness assembly (built with SDK 10) on .NET 11 (`DOTNET_ROLL_FORWARD=LatestMajor`,
  serial and parallel). `cross_matrix.py` gates its stage 1 and 2 cases against `linux-net10-serial` and `windows-net48-serial`
  (`GATE_PAIRS`); the raw runtime probes `probe.bigint-double` and `probe.round-remainder` (`RUNTIME_PROBES`) are listed per pair,
  not counted and not gated: they record what the runtime itself does.
- Budget: about 70 runner minutes per batch, about 35 to 40 per leg (the single job took 52 to 68 minutes on 2026-12-26 before it
  ran into the limit); at most 12 batches a day, and batches with only Markdown that no test reads skip.

## 2.18 The job `linux` in jobs split by time (owner 2026-12-07, seven jobs since 2026-12-28)

**Now (owner 2026-12-28: merge builds of 20 minutes, within 20 runner slots).** `tools/linux_split.py` packs the test classes into
`JOBS` = 7 jobs by the times of `tools/linux_times.json` (the last job takes every class that no other job names, so each test runs
once). Refresh the table from the `full-run-trx-*` artifacts of a master run with `tools/net48_split.py times`. The steps that are
not tests of that project are `linux-packages`, `linux-harnesses` and `linux-tools`. `test_linux_split.py` checks the split and the wiring. Slots of a
merge build at its peak: 7 test jobs, `linux-packages`, `linux-harnesses`, `linux-tools`, `netstandard`, 3 `windows-net10` jobs and, when the PR changes
what `determinism.yml` runs, 5 determinism jobs: 19 of 20, which leaves one for quick checks. The text below this paragraph is the
history of the three shards by name.

The job `linux` was the critical path of the full matrix: 35 min median and 46 min p90 (run 47918336549), `time-rule` waits for it. Its test step (net10.0) took about 20 min for 29,916 tests; the summed test durations were 4304 s on the 4-core runner, so the step was already fully parallel and only more jobs cut it. It is now a matrix of three legs, named `linux`, `linux-b` and `linux-c` (`tools/master_batch.py` `REQUIRED`).

- **Filters**: `tools/ci_scope.py --linux a|b|c` prints the `dotnet test` filter (`LINUX_SHARD_A`, `LINUX_SHARD_B`, `linux_filter`). Shard a is the classes whose name contains a substring of `LINUX_SHARD_A`, shard b those of `LINUX_SHARD_B` that are not in a, shard c everything else, so every test runs exactly once. The tier filter is unchanged: `Category!=Nightly`, and `Category!=Slow` unless `FULL_TIER`. `test_ci_scope.py` (`LinuxShards`) checks that the shards are disjoint and complete over every test class of the project, that every listed substring matches a class, and the wiring in `ci.yml`.
- **Balance** (first sharded full run 47934495615, PR #2388, GitHub API job steps and the `time-rule` log): leg `linux` 24.9 min (build 1.1, test step 13.2 for 2784 s summed and 7888 tests, non-test steps about 10.4: benchmark and demo builds 4.5, benchmark analysis 1.4, g3cli 1.0, mesh fuzz 1.0, reader fuzz 0.7, pack 0.5, Clipper2 0.4, CI scripts 0.3, audit and mesher gates 0.5), `linux-b` 11.2 min (2107 s, 9128 tests), `linux-c` 13.4 min (2497 s, 13188 tests), `isolated` 13.9 min. A leg's test step runs about 3.5 s of summed test time per wall second, and the build and runner setup are about 1 min per leg. The first split balanced the summed test time only, so leg `linux`, which also ran the non-test steps, was 12 to 14 min behind the others.
- **Rebalance (owner 2026-12-07)**: the legs are balanced on test wall plus fixed steps. The benchmark steps (build of the benchmarks, predicate compiler, adversarial run and demos, error bound audit, mesher acceptance gates and the golden-row check, benchmark analysis; about 6.5 min) moved to leg `linux-b`, which also has the benchmark build they need (`--no-build`, `TERRAIN_BENCHMARK_DLL`). Leg `linux` keeps the package, CLI, Clipper2, smoke, fuzz and CI-script steps (about 4 min). `LINUX_SHARD_A` is now Terrain, Tet, Quality, Triangle, `LINUX_SHARD_B` Meshing2, Alpha, Rounding, Volume, Boolean (Solid, Polyhedral, Reducer, Robust, Scenario moved to c). Expected, from the per-test durations of the unsharded run 7526 scaled per old shard to the sums above: summed test time a 2307 s, b 1878 s, c 3201 s, so the legs end after about 16.2, 16.3 and 16.3 min (before 24.9, 11.2, 13.4) and the full matrix is about 17 to 18 min instead of 25.5, with `isolated` (about 14 min) no longer far behind. To be confirmed by the next full run; rebalance from its `--by-class` log.
- **Other legs and jobs**: the steps that are not net10.0 shard tests (CLI and Clipper2 tests, pack and smoke tests, fuzz harnesses, the tool tests, the artifact `linux-results`) run in leg `linux` only, the benchmark steps in the job `linux-tools` only (moved out of leg `linux-b` on 2026-12-14). Each leg uploads its trx as `full-run-trx-a/b/c`. `time-rule` downloads the three, passes them to `tools/trx_durations.py` together (a missing shard trx is reported and the rule is not judged) and prints the summed duration per trx file and the 25 largest classes (`--by-class 25`) in its log: rebalance the lists from there when a shard drifts more than about 10 % from a third. `time-rule` and `full-ci-status` keep `needs: linux`, which covers the matrix (its result is the worst of the three legs).

**Update 2026-12-14 (owner, CI time analysis).** The benchmark, predicate-compiler, error-bound-audit, 2D-mesher-gate and benchmark-analysis steps (5.7 min) are the job `linux-tools`, in parallel with the three test legs; `full-ci-status` needs it and `tools/master_batch.py` counts it (`NEWER`). Leg b is tests only, and the `Quad` test families moved from shard c to shard b (estimated legs 12.1 / 11.7 / 12.3 min instead of 12.1 / 14.5 / 14.4; re-measure with `tools/trx_durations.py --by-class`).

**Update 2026-12-22 (owner).** Leg c's test step had grown to 21.7 min against 9.9 (a) and 12.5 (b) (medians of 19 full-ci runs).
`Lignite` moved from c to a, and `MeshMitered`, `MeshRobust`, `Remesher` and `Reducer` from c to b: estimated test steps 11.6 / 16.4 /
16.5 min, so the three jobs end together and a full-ci run is about 5 min shorter. Runs of the same code differ by up to 1.4x, so
judge the balance from the medians of several runs. To undo: remove the five substrings in `tools/ci_scope.py`.

**Update 2026-12-28 (owner).** The repair tests had grown: `Alpha` moved from b to a and `MeshRobust` from b to c (estimated test
jobs 36 / 37 / 37 min instead of 41 / 52 / 25; the `net11` legs keep their classes). The net48 legs of a pull request keep about
their number but are filled by the times of `tools/net48_times.json`, not by Windows .NET 10 times (estimated 34 / 35 min instead of
49 / 23). `tools/net48_times.json` was refreshed, so the daily net48 run has five jobs instead of four.

**Update 2026-12-28 (owner, second).** On a PR the net48 job runs the platform set and the changed test classes only; the tests of
changed library types (mostly repair tests, 93 % of the net48 minutes of one batch) run on net48 in the daily run. A net48-only
fault there shows up to a day after the merge. `windows-net10` splits at `WINDOWS_LEG_SECONDS` = 2000 (up to three jobs for a batch),
and `determinism.yml` runs its Linux checks in a job of their own (`linux-checks`).

## 2.19 CI audit: cuts by value (owner 2026-12-08)

A 30-day audit of what the CI jobs cost and caught (owner approval 2026-12-08 in the coordinator session; implemented in one PR, one
commit per item). Last 14 days: about 51,000 Linux and 13,000 Windows runner minutes, 95 % of them on pull requests. What each cut
removes, and what stays as the gate:

| Item | Change | Audit fact |
|---|---|---|
| 1 | `isolated` and `time-rule` run on master batches, `workflow_dispatch` and tags, not on a PR | `isolated` was 27 % of the PR Linux minutes with no real catch in 30 days; `time-rule` ran with `RATCHET_ENFORCE=0` (report mode) |
| 2 | Path gates on a PR (`tools/ci_scope.py` `path_gates`): benchmark analysis (`benchmarks/**`, `tools/FPTaylorPilot/**`), reader and mesh fuzz-harness tests, Clipper2 test, pack and smoke, the 2D mesher acceptance gates (its sources, the exact predicates, `benchmarks/Meshing2Benchmark/**`); the print preparation demo (`demos/PrintPrep/**` and the operations it chains, owner 2026-12-21: built in every full run) | 0 failures in 30 days each (the demo is new) |
| 3 | `new-tests-on-base` runs only with the label `bugfix` | 23 failures in 30 days, all the `bugfix` rule itself |
| 4 | The tier rule is a step of leg `linux` (a), not a job | 0 failures in 30 days; its own runner paid the checkout, setup and build again |
| 5 | `runtime-watch.yml` weekly (Mondays 01:17 UTC) | the daily output was comments on the tracking issue #1462 |
| 6 | `determinism.yml`: the `windows-arm64` leg runs on master, schedule and dispatch, not on a PR | 0 catches |
| 7 | `quick` always runs the convention tests (`SMOKE`: `EdgeKeyHashTests`, `MeshMiteredOffsetTests_EdgeKeyHash`, `XmlDocumentationTests`) and the g3cli contract tests (`G3CLI_QUICK`: `ResultFieldsCliTests`, `McpTests`) | these scan the whole library and failed only in the full matrix |
| 8 | A `workflow_dispatch` run of `ci.yml` posts the status `full-ci` on its head | it was skipped on dispatch (`new-tests-on-base` and `determinism` are skipped there) |
| 9 | `coverage.yml`: findings (exit code 1) are a warning and the step summary, incomplete evidence (code 2) stays red | red on 11 of 11 scheduled runs, step "Changed-line coverage" |

**Cost of item 7** (4-core container, after the library build): the three library classes are 8 tests, 1 s of test time and about 8 s of wall time with the test host; the g3cli step is 42 tests, 3 s and about 5 s of wall time plus 5 s to build `tests/g3cli.Tests`. About 20 s added to a quick run of about 5 minutes; a PR that changes no library and no `tools/g3cli` file adds nothing.

**Gates that stay.** `full-ci` still requires `linux` (all three legs, with the tier rule), `netstandard`, `windows-net10`, and
`new-tests-on-base` when `bugfix` is set; a leg skipped by design passes, a failed one does not. On a PR the steps of item 2 run when
their area changed, on master batches, dispatch and tags always (`--all`), and a change to `ci.yml` or `tools/ci_scope.py` runs all
of them. A PR that does not change the Clipper2 add-on still builds it (a library API break is a compile error there).
Unchanged: the golden-row reason check, the CI-script tests, the error bound audit, the net48 Clipper2 step.

**What a PR no longer checks.** The ratchet of `SLOW_BACKLOG.txt` ("a PR may not add to the base list") and the Slow-tag time rule
are judged on the master batch; the first run that fails there is bisected with `tools/master_bisect.py` (2.14). A test above the
rule can now reach master and is found there.

**`workflow_dispatch` status (item 8).** The run (without `batch`) posts `full-ci` on the branch head (a branch without a PR, a draft PR), so a manual
run is a gate like a PR run. It posts nothing when the head has an open ready PR (that PR's run is the gate: a dispatch has no base,
so it cannot run `new-tests-on-base` or the determinism comparison, and it must not turn a red PR status green). A dispatch tests
the branch head, not the merge with the base.

**Coverage (item 9).** Diagnosis (run 47838829387, job `gate`): the step ran correctly. `tools/changed_line_coverage.py` found 786 of
15,140 changed executable lines uncovered over the week and exited 1 (its policy: report uncovered lines of merged PRs, which nobody
had cleared). Every scheduled run since 2026-11-12 ended red for that reason. It is a finding, not a broken step, so it is a report now.

**Every test judged alone (owner 2026-12-22, #1928).** `time-rule` runs the tests of 5 s or more in the full run that `isolated`
did not run (untagged, not on the backlog) alone before it judges them, so contention in the full run is no longer a violation.
The limits (5 s, 10 s with `Slow`, 20 s as a potential defect in any run) and the report mode are unchanged. To undo: remove the
steps "Which tests are still to run alone" and "Run them alone" from `time-rule`.

## 2.20 Merge train (owner 2026-12-14)

**Why.** Measured 2026-12-14 over 7 days (the CI time analysis of 2026-12-14, in the project files): the jobs of the full matrix did not get slower (linux 12 min, linux-b 14-15, linux-c 13-16) but the median wall time of a full run went from 17 min (12-08 to 12-10) to 29 min (12-13) and 36 min (12-14), because jobs wait for a runner: the repository's 20 parallel jobs are shared by all workflows, and one full run per PR head costs about 0.9 runner-hours (about 57 a day).

**What.** `tools/merge_train.py` lands several review-approved PRs with one full run (no GitHub merge queue for a personal account; prior art: bors, Tide, Zuul). `plan` lists the eligible PRs. `build` uses plain git: the staging branch `train/<UTC time>` at master's head, up to 4 PR heads merged in with merge commits (a conflict is aborted and named), pushed as a new branch. `test` opens the pull request `train/<time>` to master with the label `full-ci`; its run posts `full-ci` on the head. `wait` polls it. `land` merges that PR with the normal merge call (`sha` = the tested head, so a changed head is refused); the merge commit contains every PR head, so GitHub marks them merged. `run` does build, test and wait, and lands only with `--land`.

**Eligible PRs.** Open, ready, base master, the label `merge-train` (set by the coordinator after the review, instead of `full-ci`), the check `quick` green on the head (its newest run that ran decides; if every `quick` run is skipped, the scope found no library change and the PR may join). `land` checks this again for every PR and refuses the batch if one is closed, a draft, relabelled or retargeted since the build. Not eligible: PRs with the label `bugfix` (new-tests-on-base needs each PR's own base). They keep their own full run and merge as before. A PR that changes what the determinism comparison reads may join: the train is a pull request, so `determinism` runs on the union of the changes.

**Merge rule (changed).** For a PR in a train the rule "the commit status `full-ci` is green on the final head" becomes "`full-ci` is green on the batch head that contains the PR's final head, and nothing was pushed to the PR after the batch was built" (a push to a PR after `build` is not in the batch: the PR lands with the head that was tested and stays open for the newer commits). A PR outside a train follows the old rule. No force push and no branch deletion: the staging branches stay and can be deleted by the owner.

**Master batch.** The train PR's run has no `isolated` and `time-rule` (master batches only), so a landing does not count as a tested master head: the next batched master run (every 2 hours at most, as for any merge) tests the merge commit, with those jobs. No extra run follows from a train. `land` checks `master` against the batch's base twice (before the PR re-checks and right before the merge call; with `--allow-moved-master` against the master the checks of that option were made on); what remains is the few seconds between that check and the merge, and the master run catches it.

**Master moved (owner delegation 2026-12-14).** A run takes 30 minutes and master moves every few minutes, so `land` accepts a moved master only with `--allow-moved-master`: the train PR must be mergeable per GitHub, a trial merge (`git merge-tree`) of the new master and the staging head must be clean, and no file that master changed since the base may be one the train changed. The landing comment lists the commits master moved by (the first 20). Otherwise it refuses and a new train is built. Disjoint files and a clean merge do not prove semantic independence (master could add a caller of an API the train removes in another file). The batched master run is the safety net, as for every normal PR (which also merges without being up to date); if it turns red after a train landing, stop using the flag.

**Red batch.** Re-run with half of the PRs (`build --prs 12,15`, then the other half); the culprit is in the red half. `tools/master_bisect.py` works on master's history as before.

**Needs.** Run it in a fresh clone of the repository (the build checks out and resets branches; the script refuses a dirty tree or a foreign `origin`, any force or delete flag, and any branch outside `train/`). `git push` of new branches and a token with pull-request write (open, label, merge), statuses read and issues write (a comment on each landed PR). Cloud sessions can do this: their proxy refuses the Git Refs, Merges and dispatch endpoints, which the script no longer uses. Whether the PR may be merged depends on the branch protection of master: `land` reports a refusal and changes nothing. The merge commit is new, so the next master run tests it once (same tree as the tested head).

## 3.1 Micro benchmarks with regression detection

BenchmarkDotNet (MIT) covers the kernels:
- the exact predicates;
- AABB tree queries;
- the fast winding number;
- the exact arrangement on a fixed input;
- reducer and remesher passes.

It runs by hand and in a scheduled workflow. The results are compared with the last stored run. Shared CI
runners are noisy, so only large changes (more than 20 %) are flagged, and a performance claim in a PR
still needs before/after numbers from one machine (CLAUDE.md).

## 3.2 Complexity tests

Each operation with a nested loop over the input gets a scaling test, which counts work at n and 4n
(candidate pairs, visited cells, or time with a wide margin). It is cheaper and less noisy than timing.
Past cases: #63, #72, #105.

Wall-clock budget tests must not compete with other test collections in the same runner. The collapsed-corridor
oracle check remains in `QualityMesh2CollapsedPartsReportTests` with its unchanged input, result assertions and
budget, but that class uses the `Meshing2OracleTiming` collection with `DisableParallelization = true`.
The scheduling regression in `RobustnessSweepRemainingTests` checks both the assignment and opt-out metadata.
This uses xUnit's [collection-level parallelism opt-out](https://xunit.net/docs/running-tests-in-parallel), not a
suite-wide concurrency change; it does not eliminate noise from unrelated processes or other test assemblies.

## 3.3 Runtime watch (extreme cases, nightly)

`.github/workflows/runtime-watch.yml` times a fixed list of known extreme cases of the Exact Boolean and the Alpha Wrap
weekly on Mondays at 01:17 UTC on master (daily from 2026-11-13 to 2026-12-07; weekly since the CI audit of 2026-12-08, 2.19) and on demand (a full run is about 1 h typical, about 4 h
if every case hits its timeout; a run under way is never cancelled by the next trigger) (`tools/runtime-watch/cases.json`, run by `tools/runtime_watch.py`). Owner decision 2026-11-12: it
watches the tail, not the median. Each case is one process per run (isolated, never two cases at once), a few repeats,
the median counts; the machine (CPU, cores, memory, dotnet) is recorded. Procedural cases run directly; Thingi10K meshes
are fetched at run time by the nightly job only (never committed, never fetched by a PR-tier test).

Outlier rule (`rules` in the case list): a median more than 1.3x the median of the last 10 runs of the case and more than 1 s
above it (a regression), applied once the case has a baseline; a failed or timed-out case. There is no absolute time limit:
the 20 s limit is for tests, not for the tail cases (owner 2026-11-15, #888; before, a median over 20 s was flagged `hard`
and made 28 of 35 cases outliers on the first run). A case is judged from 3 earlier successful runs on (`min_runs`; the
median of one or two runs flags any noisy first night, from three one outlier cannot set it, owner 2026-11-16, against the median of
the runs that exist up to 10); before that the report marks it "baseline building (n of 10)" (n successful runs so far,
until the window of 10 is full) and it gets no flag. The
job summary lists all cases (a "night" below is a run; with the weekly cadence a baseline needs 3 weeks, a full window of 10 runs 10); one tracking issue, "Runtime watch: outliers", gets a comment only when something is new (none of the last 3 nights had the flag: a
regression or a failure), so a known slow case is not repeated every night. Results are a workflow
artifact; the history (`history.json`, last 60 entries per case, plus one result file per commit) is on the data branch
`runs/runtime-watch` (never merged). A run with a case subset (`only`) does not update the history. GitHub-hosted runners
vary, so the absolute 1 s and the 1.3x are a floor; a persistent step change enters the rolling median after about five nights.

Add a case: an entry in `cases.json` (`area` boolean or alphawrap, `kind` procedural or thingi, `setup` and `run` argv lists with
`{work}`, `{dll:Project}` and `{thingi:ID}`, `time_field` the JSON field of the run's last output line, or `wall`), then
`python3 tools/runtime_watch.py validate tools/runtime-watch/cases.json`. The tooling's tests (`tools/test_runtime_watch.py`:
rule, case-list parsing, runner on stub commands) run in the PR tier without network or dotnet.

Lever A/B (manual): `.github/workflows/benchmark-ab.yml` (`workflow_dispatch` only, no data pushed) builds `BooleanComparison` at two refs and runs
`profile` on listed Thingi ids alternately (AB, BA, AB, ...) in one job on one runner, so runner speed cancels; with `switch` (`profile --ab <name>`) both sides run interleaved in one process. It prints medians, the B/A ratio and
the result hashes; a case counts as a regression only if the ratio is above 1.02 and the ranges do not overlap, and a hash difference fails the run.

## Test impact analysis (studied, not built)

Running only the tests whose coverage touches a change was studied on 2026-11-13
([study](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5/docs/design/TEST_IMPACT_ANALYSIS.md)). Owner decisions of that day: a miss that the master or nightly run
catches is acceptable; measure first and build only if at most 40 % of the tests would be selected (first local
measurement: 13.4 % on average); extend `coverage.yml` instead of adding a workflow; 10 % of PRs run in full, at most 1 miss per 50 merges; 20 merges in shadow mode
before anything gates; `linux` only. Nothing is built until a measurement on master data shows a saving worth having.
