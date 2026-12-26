# Retired Mutation Testing & Changed-Line Coverage

Back to [QA Hub](README.md) · [docs/internal/QA.md](../QA.md)

---

## 2.2 Mutation testing: retired 2026-12-07

Stryker.NET mutation testing of the exact code (shards under `tests/mutation`, the workflow `mutation.yml`) was removed on
2026-12-07 by owner decision. Reasons:

- It found no defect. A 30-day analysis (2026-12-03) of its runs found 1 weak real defect in 3,313 runner hours (35 % of them
  cancelled, 153 failed jobs) and none of 40 sampled bugs found by a mutation run; it had already stopped gating any merge.
- Its maintenance was costly: the shard setup (configs, offsets, filters, baselines, incremental runs) was about 11 % of all master
  commits in the last 30 days (203 commits that did nothing else, +15.6k/-5.1k lines in `tests/mutation`).

What stays: the hand-mutant rule (CLAUDE.md, "Review before every merge"). The review of a PR that touches exact arithmetic
(`math/Exact*`, `math/AdaptivePredicates.cs`, implicit points), `mesh_ops/ExactMesh*` or an error bound lists the mutants it applied by
hand, each with the input that kills it; a survivor gets a test in the same PR. Scripts with fixed hand mutants stay
(`tools/certificate_hand_mutants.py`, `tools/coverage/check_mutants.py`).

What was removed: `tests/mutation` (configs, tooling, README), `mutation.yml`, `MutationConfigTests`, the Stryker tool entry, the
"no mutation marker" CI step, the label `mutation`. Tests that were written for a shard filter stay as ordinary tests; the
`// Stryker disable` comments in library code are inert and stay (they hold the reasons why a mutant is equivalent). The
history is in git (before 2026-12-07) and in the historical documents of `docs/internal/design`, `docs/internal/research` and `docs/internal/perf`.

## 2.6 Coverage in CI

- coverlet.collector (MIT, pinned 6.0.4) collects Cobertura coverage in its own workflow, `.github/workflows/coverage.yml`,
  **not on pull requests**: coverlet makes the suites about 3x slower (a first version in the PR jobs took 59 min for
  the core fast tier alone, and eight parallel shards were limited by the runner quota), so the gate runs cyclically
  (owner decision 2026-11-10): once a week on master since 2026-12-03 (it was nightly; cron `41 3 * * 1`, Mondays 03:41 UTC,
  04:41 Berlin in winter; a daily run was red every day on lines nobody cleared, owner 2026-12-03,
  [ci-and-gates.md](ci-and-gates.md) 2.16; the dispatch path and guard are in ci-and-gates.md 2.12) and on demand (`workflow_dispatch`, optional `ref`
  input: a branch is then checked against the last evaluated master run) and once on a pull request that changes the workflow or the gate (that run reports but never fails: its findings belong to other pull requests). The existing Microsoft.NET.Test.Sdk 17.8.0
  supplies the integration; Windows/net48 runs do not collect coverage.
- The `core` jobs run the core suite in four shards by test class (`tools/coverage/shard_filter.py`), **including the
  Slow tier** (nobody waits for this run), without Nightly; the `gate` job runs the CLI and Clipper2 package suites and
  merges the reports (per line the maximum of the hits; several reports per suite are shards). Two tests with a
  wall-clock budget (`RobustnessSweepTests.Sweep_SameResultUnderSimilarity`, `UVAtlasTests.UVOverlap_MixedSizes_NotQuadratic`)
  fail under the instrumentation and are excluded **in this run only**; the normal CI jobs keep enforcing them. A failing
  test does not fail a collection step (a missing report fails the gate); `SingleHit` in `tests/coverage.runsettings` (one hit per line is all the gate needs) avoids coverlet's per-hit counters, which made one shard of the first run exceed 150 min; `--blame-hang-timeout` names a hanging test.
- `tools/changed_line_coverage.py` requires **100% of the changed executable lines** in the core library,
  `addons/geometry3Sharp.Clipper2` and `tools/g3cli` to have at least one hit across those runs. Existing unmodified gaps do
  not fail it. There is no whole-library or branch-coverage threshold.
- The comparison base is the HEAD of the last run that evaluated its lines (its `gate-result` artifact, uploaded for exit
  code 0 and 1, not after incomplete evidence; artifacts are kept 90 days and the last 60 master runs are searched, ample for a
  weekly cadence), else the master of 7 days ago (24 hours before the weekly cadence). So one run checks a week of changes. With `--attribute` the report names, per
  file, the pull request that introduced each uncovered line (git blame, then the first-parent merge that brought the
  commit in, else the `(#N)` of a squash subject, else the short hash). The job summary lists them and the scheduled run
  fails when there are any. A weekly report blocks no pull request: uncovered lines become follow-up work (a test) for the owning session. There
  is no exemption marker in the code; the only exception is the reviewed list below.
- **Unmeasurable lines** (`tools/coverage/unmeasurable_lines.json`, owner decision 2026-11-11): the one place where an
  uncovered changed line is excused, for a line that no coverage run (net10.0) can hit: a branch that runs on .NET
  Framework only, the catch of a platform probe, an invariant guard. Dead code is deleted, not listed; invariant guards are the
  exception, kept on purpose: the two in `ExactMeshBoolean.cs` (deleting them needs the exact-code review and the 6 h
  Boolean shards for no gain) and five in `DualContouring.cs` (a hot, subtle file where deleting a guard would turn a
  broken invariant into a silent wrong result), and, from #959 (owner 2026-11-16), the walk and insertion guards of `Delaunay3.cs`
  (point location and the star-shape growth, which the exact predicates make unreachable) and the requeue and lemma-check
  branches of the round carving in `MeshAlphaWrap.cs`, each with its reason in the list. An entry is `{file, text, after, reason, approved_in}`: the line is the one with that stripped
  text whose nearest previous non-blank lines are `after` (a list, nearest first), unique in the file, so a new line of
  the same text elsewhere cannot take its place and edits elsewhere do not matter; it excuses that one line only;
  `approved_in` is the PR (`#123`) whose review approved the entry. The list is checked on every run, not only for
  changed lines: an entry whose line is gone or not unique, is not an executable line of the reports any more, or is covered
  now **fails the gate** (exit 1, no stale entries). A malformed list, or an explicitly given list that does not exist, is
  exit 2. The summary counts the excused lines next to the covered ones.
- Limits, stated so that nobody reads more into a green run than it says: (1) only lines with a sequence point are
  measured; changed lines without one (continuation lines of a statement, code in a conditional-compilation branch the
  test build does not compile such as `#if NETSTANDARD2_0`, methods with `[ExcludeFromCodeCoverage]`) are listed as
  `unmeasured_lines` in the JSON and counted in the summary, not failed; (2) hits are merged by maximum per file and
  line over all class records and suites, so a line that several class records list (field initializers copied into each
  constructor, generic instantiations, iterator state machines) counts as covered when one of them ran; (3) a renamed
  or moved file is checked as new code (`--no-renames`), its old gaps are reported and attributed by `git blame` to the
  PRs that wrote them; (4) a finding is reported once: the next run starts at the HEAD of this one, so lines nobody
  covered do not come back unless the work-list from the artifact is kept; (5) `--expect-shards core=4` makes a core
  shard without a report incomplete evidence (exit 2), but a test class that matches no shard filter would be missed
  (it shows as uncovered lines, never as a false pass).
- The base is only accepted from a run whose HEAD is an ancestor of master (a manual run of a branch on master does not
  move it). Added files and renames are checked as added lines; deleted lines are ignored. Coverlet's class-level line records
  define executable lines, so comments and whitespace within a measured file need no hits. Missing, malformed or empty suite reports fail the gate (exit 2). A changed source file that no report lists (`files_without_executable_lines` in the JSON; the first run found `core/ExactCodeAllowList.cs`, a data table) has no executable code, because coverlet lists every method of the instrumented assemblies, hit or not: it is reported and does not fail the run. Tests, benchmark code, documentation examples, assembly metadata
  and build tools are outside this gate. The unit tests of the gate run in the `linux` job of `ci.yml`.
- Optional `--slow-coverage-dir` (a second core report over `Category=Slow` only) reports lines that only the Slow tier
  hits as `covered_only_by_slow`; the cyclic run does not need it, because it collects the Slow tier with the rest.
- Local reproduction from a clean committed checkout, using the same SDK as CI:

  ```sh
  rm -rf test-results
  dotnet test tests/geometry3Sharp.Tests -c Release --filter "Category!=Nightly" --collect:"XPlat Code Coverage" --settings tests/coverage.runsettings --results-directory test-results/core
  dotnet test tests/g3cli.Tests -c Release --collect:"XPlat Code Coverage" --settings tests/coverage.runsettings --results-directory test-results/cli
  dotnet test tests/geometry3Sharp.Clipper2.Tests -c Release --collect:"XPlat Code Coverage" --settings tests/coverage.runsettings --results-directory test-results/clipper2
  python3 -m unittest discover -s tools -p 'test_changed_line_coverage.py' -v
  python3 tools/changed_line_coverage.py --base origin/master --attribute --coverage-dir test-results --json test-results/changed-line-coverage.json
  ```

  (the core run takes about an hour with coverage; `--filter` on the classes of the changed files is enough locally).
  Exit codes: 0 covered/no changed executable lines, 1 uncovered lines, 2 incomplete or invalid evidence. Use a fresh
  results directory: a stale report left in it would mask a gap. Coverage demonstrates execution, not assertion quality;
  mutation gates remain.
