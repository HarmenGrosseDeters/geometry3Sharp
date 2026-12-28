# Working on geometry3Sharp

How we work with agents (tiers, task brief, review): [docs/internal/AGENT_WORKFLOW.md](docs/internal/AGENT_WORKFLOW.md).
Direction, phases and open items: [docs/internal/ROADMAP.md](docs/internal/ROADMAP.md) (an index; details in `docs/internal/roadmap/`). Sources of ported or implemented
methods: [docs/SOURCES.md](docs/SOURCES.md). Test strategy: [docs/internal/QA.md](docs/internal/QA.md), local
setup (SDK install): [docs/internal/QA.md#5-local-setup](docs/internal/QA.md#5-local-setup).

## Rules

- Everything is in English: answers to the user, messages between sessions, code, comments, commit messages, PRs and docs.
- Times for the user are given in the Europe/Berlin time zone (CET / CEST), not in UTC, eg "08:40 (Berlin)".
- Every change comes with tests, if possible ones that fail on the old code. Check them with mutations
  (break the change, the tests must fail). CI runs the test methods a PR adds against the base branch's library and
  reports which fail there (`New tests on base`, `tools/new_tests_on_base.py`); with the label `bugfix` at least one
  must fail.
- A new or changed operation also gets: an invariance test over `Similarity.All()`
  (`tests/geometry3Sharp.Tests/Harness/Invariance.cs`; the 2^k scales must give the same result bit for bit),
  a reuse test (compute twice on one instance) if it has `Compute()`, and a determinism test (parallel equals
  serial, repeated runs) if it has a parallel path. Tests of a success path check the result (closed,
  manifold, finite, eg `MeshRobustRepair.NotCleanReason`), not only the status.
- Test time (owner 2026-11-09): a test takes at most 5 s, judged on the time it takes alone, linux net10.0 (owner 2026-12-22; the master
  batch and manual runs, not each PR, re-run alone the tests tagged `Slow`, those on `SLOW_BACKLOG.txt` and every other test of 5 s or
  more in the full CI run). A test or a library operation on one input above 20 s in
  any run, the full run included, is a potential defect and gets an issue with a diagnosis.
  20 s is the alarm, not the target: a speed result reports time, expected time and their factor
  ([docs/internal/qa/benchmark-rules.md](docs/internal/qa/benchmark-rules.md), "How fast should it be").
  Exceptions up to 10 s carry the `Slow` trait and a one-line reason in the test; nothing above 10 s. A check that
  needs more (a corpus, a soak or long determinism run) is made cheaper with the same power (smaller procedural
  inputs, shared work, split cases; a mutant the old test kills must still be killed) or moves to a benchmark or a
  scheduled job. The scheduled tier is `[Trait("Category", "Nightly")]` (`.github/workflows/nightly.yml`, daily on master and
  on demand; PR and master CI exclude it): only for a check whose run is the check and takes more than 10 s, with the
  reason in the test (eg the exact reference path of the 2D mesher oracle); it must still finish in the job's time budget.
- Options (owner 2026-12-28): add one only if a caller can judge it; otherwise choose automatically. Tuning constants are
  not public. A new option that starts switched off needs, in the same PR, an issue that names the test it must pass and a
  date at most four weeks ahead, and its XML doc says "Experimental" with both. By that date it becomes the default, is
  removed, or stays with one sentence on who turns it on and why. `SolidOps` carries only the options most callers set.
- A new reader or input format is added to `ReaderFuzzTests`.
- Licenses: implement from papers; port only from MIT / Apache / BSD / zlib sources, never from GPL code (CGAL,
  parts of TetWild). List the sources in `docs/SOURCES.md`.
- Do not commit mesh files (Thingi10K and other test meshes have their own licenses); generate test meshes
  procedurally.
- Stay API compatible with upstream 1.0.324. Enforced: `dotnet pack` validates the API against the 1.0.324
  package and fails on a break; an intentional break goes into `CompatibilitySuppressions.xml`, justified in the PR.
- In the exact code (`math/Exact*`, `math/AdaptivePredicates.cs`, `mesh_ops/ExactMesh*` and the exact files they call,
  listed in `.editorconfig`) FMA, `float` and parallel loops are build errors (`BannedSymbols.txt`, analyzers
  G3E0001-3). A new parallel loop there needs a review (no floating-point reduction across threads) and an entry in
  `core/ExactCodeAllowList.cs`.

## Cost controls

Binding for every session: [AGENT_WORKFLOW.md](docs/internal/AGENT_WORKFLOW.md) section 8 (budget rules, messaging, runner
sessions).

Benchmarks and real-data runs follow docs/internal/qa/benchmark-rules.md; the dispatch guard enforces pilot first.

## Before every push

Docs-only changes (only `*.md` files) run `python3 tools/check_docs.py` locally and trigger the fast `.github/workflows/docs.yml` check in CI; the full library CI (`.github/workflows/ci.yml`) skips them. Exceptions: `docs/internal/design/FIXED_WIDTH_EXACT_POINTS.md`, whose bound table
`GeneratedPredicatesTests` checks against the generator, runs CI and the generator tests; `docs/internal/design/DETERMINISM_PROOF.md`,
whose stage 0 ledger `DeterminismScopeAnalyzerTests` checks against `DeterministicApis.txt`, runs CI and those tests; and so does all
other Markdown that a test or the tier rule reads (`tools/ci_scope.py` `CI_MARKDOWN`: the `.md` entries of `SHARED`, eg
`docs/OPERATIONS.md`, and `docs/guides/**`).

Before any other push, run the tests of the changed classes and of the classes that call them, not the whole suite
(owner 2026-12-24). This is the only rule on which tests to run before a push; other files point here. `tools/ci_scope.py`
works out the selection (run it on the committed branch; the `[ -n ]` guard matters, an empty filter runs everything):

```
f=$(git diff --name-only origin/master...HEAD | python3 tools/ci_scope.py --quick | sed -n 's/^filter=//p' | sed 's/Category!=Slow&//')
[ -n "$f" ] && dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --filter "$f"
```

Add by name a calling class it missed (it follows callers one level, and not for a type that many files use). If `ci_scope.py --quick`
prints `broad=true` (run it without the `sed` to see), the selection misses callers: add the direct callers' test classes by
name, not the whole suite. A change to
`tools/g3cli`, an add-on or a tool also runs the tests of that project or tool. Also run `python3 tools/check_docs.py`, the
builds of all targets (net10.0, netstandard2.0, the net48 test projects), `dotnet pack` (API validation) and the builds of
the benchmarks whose code changed (net48 with `-p:BenchNet48=true` or `-p:OS=Windows_NT`). The complete suite runs in
`full-ci` or the merge batch, never by hand for a PR; that holds for exact code and parallel paths too. A lane whose PR
fails in `full-ci` on something these checks would have caught counts as overloaded (AGENT_WORKFLOW.md section 8).

One PR per feature, as clean commits, not stacked sub-step PRs; hand-applied mutants for exact
code (no mutation tool: Stryker was retired 2026-12-07, below); an upper-bound check before any performance spike; and before designing an
optimization or algorithm, a search of the library for existing building blocks and a literature check
([AGENT_WORKFLOW.md](docs/internal/AGENT_WORKFLOW.md) sections 2, 3 and 8); and a short prior-art check before options go to the owner
or when a finding hits a fundamental limit (section 2).

The other checks, as in `.github/workflows/ci.yml` (packs and package smoke tests only if packaging changed):

```
dotnet pack geometry3Sharp_netstandard.csproj -c Release -o <dir> -p:Version=1.0.0-ci.1
dotnet run --project tests/PackageSmokeTest -c Release -p:G3PackageVersion=1.0.0-ci.1 -p:G3PackageSource=<dir> -- <dir>/geometry3Sharp.Robust.1.0.0-ci.1.nupkg
dotnet build tests/geometry3Sharp.Tests -c Release -f net48 -p:TestNet48=true
dotnet pack addons/geometry3Sharp.Clipper2/geometry3Sharp.Clipper2.csproj -c Release -o <dir> -p:Version=1.0.0-ci.1
dotnet run --project tests/Clipper2PackageSmokeTest -c Release -p:G3PackageVersion=1.0.0-ci.1 -p:G3PackageSource=<dir> -- <dir>/geometry3Sharp.Clipper2.1.0.0-ci.1.nupkg
dotnet build tests/geometry3Sharp.Clipper2.Tests -c Release -f net48 -p:TestNet48=true
dotnet build benchmarks/<changed>/<changed>.csproj -c Release
dotnet build tools/PredicateCompiler -c Release
```

A change to a csproj, `tools/` or `docs/internal/design` also runs the fast Python tool tests of the `linux` job (a test-project include that
is missing from `SHARED` in `tools/ci_scope.py` fails there):

```
python3 -m unittest discover -s tools -p 'test_ci_scope.py'
python3 -m unittest discover -s tools -p 'test_trx_durations.py'
python3 -m unittest discover -s tools -p 'test_changed_line_coverage.py'
python3 -m unittest discover -s tools -p 'test_gate_check.py'
python3 -m unittest discover -s tools -p 'test_review_triggers.py'
python3 -m unittest discover -s tools -p 'test_check_docs.py'
python3 -m unittest discover -s tools -p 'test_master_batch.py'
python3 tools/check_docs.py
```

Where documentation changes go (enforced by `tools/check_docs.py` — avoid growing monolith files or dumping ad-hoc files into `docs/` root):
- User-facing operation docs & contracts: `docs/guides/<topic>.md` (+ link in `docs/OPERATIONS.md`, compiled example in `docs/examples/`). Keep table rows `<= 500` chars and paragraphs/bullets `<= 700` chars (ratcheted by `tools/check_docs.py`); write in present tense for library users (record behaviour changes in `docs/UPSTREAM_CHANGES.md` and put proofs/derivations in `docs/internal/design/` with a link).
- CLI / MCP commands: `tools/g3cli/docs/<domain>.md` (+ one-line index row in `tools/g3cli/README.md`).
- Algorithm papers: `docs/algorithms/<NAME>.md` (+ entry in `docs/algorithms/README.md`).
- Design specs & studies: `docs/internal/design/<NAME>.md` (+ entry in `docs/internal/design/README.md`).
- Academic papers & third-party licenses: matching domain file in `docs/sources/<domain>.md` (+ entry in `docs/sources/README.md`).
- QA policy & test-tier rules: matching page in `docs/internal/qa/<topic>.md` (+ entry in `docs/internal/qa/README.md`).
- Performance baselines, research notes, and historical audits: `docs/internal/perf/`, `docs/internal/research/`, and `docs/internal/archive/` (+ entry in their `README.md`).
- Open topics & status tracking: `docs/internal/OPEN_TOPICS.md` and `docs/internal/roadmap/<domain>.md`.

Push discipline (owner 2026-11-15, runner load: most CI runs were cancelled by the next push): push once per finished step,
after the local checks; collect review fixes into one push; do not push while the PR's CI runs, unless the push fixes a failure
it showed.

Draft PRs and spikes: before a push, build the library for all targets (net10.0, netstandard2.0) and the net48 test
project, and run the affected tests ("Before every push" above). On GitHub the full matrix
runs only with the label `full-ci` (below; a draft has no CI). Do not start `ci.yml` by hand instead of the local check; the
coordinator sets `full-ci`.

A draft PR gets no GitHub CI, so the local checks above are the gate of a draft. For a run on GitHub, start `ci.yml` by hand
(Actions tab, or `gh workflow run ci.yml --ref <branch>`; the checks attach to the head commit; manual runs run the full tier).
CI has two stages on a ready PR (owner 2026-11-23, [docs/internal/qa/ci-and-gates.md](docs/internal/qa/ci-and-gates.md) 2.14): every push
runs the job `quick` (the library builds for net10.0 and netstandard2.0 and the net10.0 tests of the changed areas,
`tools/ci_scope.py --quick`; a signal); the full matrix (linux, netstandard with net48, windows-net10, isolated, time-rule, tier-rule,
new-tests-on-base, determinism) runs only while the PR has the label `full-ci`, which the coordinator sets (like
`bugfix`, best after it: setting `bugfix` later re-runs the full matrix, `bugfix` without `full-ci` and other labels start nothing). The merge rule: the
commit status `full-ci` green on the final head (it covers all of these; for a PR of Markdown that no test reads `docs.yml`
posts it); in a merge train (`tools/merge_train.py`, [docs/internal/qa/ci-and-gates.md](docs/internal/qa/ci-and-gates.md) 2.20): green on the batch head that contains the PR's final head. Master runs batched every 2 hours (skipped when only Markdown that no test reads changed, tools-only batches without
the library suites; `tools/master_batch.py`; a red batch: `tools/master_bisect.py`), manual runs (without batch) and tags run everything; a PR that changes only
tools, benchmarks or docs the tests do not read skips the library suites (`tools/ci_scope.py`). net48 on a PR (owner 2026-12-03,
cost audit, [ci-and-gates.md](docs/internal/qa/ci-and-gates.md) 2.16) is one job `netstandard`: the net48 build of the test project, the
net48 tests of the changed areas (the `--quick` selection) and a fixed platform set (formatting, locale, libm, casts,
determinism; `tools/ci_scope.py --net48 pr`); a batched master run has the same one job without the changed areas. The full
net48 suite, split by measured time (`tools/net48_split.py`), runs once a day (`nightly.yml`, owner 2026-12-25) and on manual
runs and tags of `ci.yml`, so a net48-only failure can first show in the daily run. Locally:
`dotnet test ... --filter "Category!=Slow"` for the quick set.

Every push gets a PR; watch its CI (a draft has none) and fix red CI right away. CI runs on pull requests and on master (batched) only (a branch
without a PR, or a PR with a merge conflict, which GitHub does not run: resolve the conflict, or start it with
`workflow_dispatch`), and a new push cancels the PR's run under way.

## Review before every merge

Before a PR is marked ready or merged, review its diff (`/code-review`, or an agent that gets the code but not
the author's reasoning, so it is not anchored on it), with [docs/internal/REVIEW_CHECKLIST.md](docs/internal/REVIEW_CHECKLIST.md)
(the fault classes earlier reviews found): the classes whose diff trigger matches the diff, found by reading it or with
`python3 tools/review_triggers.py <base>...<head>`; the review names the classes it checked. Fix the findings in the same PR, or say in the PR why not. Changes
to exact arithmetic (`math/Exact*`, `math/AdaptivePredicates.cs`, implicit points, error bounds) and to
`mesh_ops/ExactMesh*` always get this review, including a check of every new error bound. Stryker mutation testing was retired on 2026-12-07 (owner decision: in 30 days it found no defect and its shard setup cost about 11 % of all master commits; [docs/internal/qa/mutation-and-coverage.md](docs/internal/qa/mutation-and-coverage.md)). The hand-mutant rule stays: the review of a PR that touches exact arithmetic (`math/Exact*`, `math/AdaptivePredicates.cs`, implicit points),
`mesh_ops/ExactMesh*` or an error bound lists the mutants it applied by hand, each with the input that kills it; a survivor
gets a test in the same PR.

Performance or quality claims are backed by a benchmark (`benchmarks/`), with before/after numbers in the
benchmark README or the PR.
