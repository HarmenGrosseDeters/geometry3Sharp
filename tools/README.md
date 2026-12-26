# Tools & CI Utilities

This directory contains the user-facing CLI/MCP server, build-time Roslyn analyzers, code generators, fuzzing/verification harnesses, and Python CI gate scripts.

---

## Applications, Analyzers & Harnesses

| Directory | Purpose | Details |
|---|---|---|
| [g3cli/](g3cli/README.md) | Headless CLI and MCP server (`g3cli mcp`) exposing mesh, 2D, terrain, and analysis operations with JSON output | [g3cli/README.md](g3cli/README.md) |
| `analyzers/G3ExactCodeAnalyzers/` | Build-time Roslyn analyzers enforcing exact-arithmetic and determinism rules (`G3E0001–3`, `G3D0001–9`) | [CLAUDE.md](../CLAUDE.md), [DETERMINISM_PROOF.md](../docs/internal/design/DETERMINISM_PROOF.md) |
| [PredicateCompiler/](PredicateCompiler/README.md) | Code generator and error-bound derivation tool for fixed-width, indirect, and double fallback predicates | [PredicateCompiler/README.md](PredicateCompiler/README.md) |
| [DeterminismHarness/](DeterminismHarness/README.md) | Cross-runtime (`net48` vs `net10.0`) bit-for-bit determinism harness and probes | [DeterminismHarness/README.md](DeterminismHarness/README.md) |
| [DeterminismReach/](DeterminismReach/README.md) | Static reachability of the sources of cross-runtime differences (libm, SIMD, hash order, ...) from the public operations, read from the compiled library | [DeterminismReach/README.md](DeterminismReach/README.md) |
| [MeshFuzzPilot/](MeshFuzzPilot/README.md) | Coverage-guided fuzzing harness (SharpFuzz + libFuzzer) for mesh operations and findings log | [MeshFuzzPilot/README.md](MeshFuzzPilot/README.md) |
| [PolygonStatisticsJudge/](PolygonStatisticsJudge/judge.py) | Exact checker of `TerrainPolygonStatistics` in Python fractions, another method than the library; `test_judge.py` plants errors it must reject | docstring of [judge.py](PolygonStatisticsJudge/judge.py) |
| [QuadJudge/](QuadJudge/QuadJudge.cs) | Judge of quad remeshing results against their input: folds (safe on thin walls), certified two-sided distance, topology, face count (`quad-reference.yml`) | class comment of [QuadJudge.cs](QuadJudge/QuadJudge.cs) |
| [ReaderFuzzPilot/](ReaderFuzzPilot/README.md) | Coverage-guided fuzzing harness for all mesh and geometry file readers | [ReaderFuzzPilot/README.md](ReaderFuzzPilot/README.md) |
| [Z3Pilot/](Z3Pilot/README.md) | SMT verification pilot scripts using Z3 for predicate, rounding-drift, and separating-axis proofs | [Z3Pilot/README.md](Z3Pilot/README.md) |
| [FPTaylorPilot/](FPTaylorPilot/README.md) | Floating-point error-bound verification pilot using FPTaylor | [FPTaylorPilot/README.md](FPTaylorPilot/README.md) |
| [ErrorBoundAudit/](ErrorBoundAudit/README.md) | Checker of the hand-written error bounds of the exact code: forward error analysis in exact rationals, one model per bound with source anchors, and an adversarial run of the library's filters against `ExactDyadic` | [ErrorBoundAudit/README.md](ErrorBoundAudit/README.md) |
| [coverage/](coverage/README.md) | Changed-line coverage gate configuration, validation data, and unmeasurable-line allowlist | [coverage/README.md](coverage/README.md) |
| `NativeAotSpike/` | NativeAOT C-ABI interop feasibility prototype (`G3Native`, C driver, `run_spike.sh`) | [NATIVE_AOT_FEASIBILITY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/NATIVE_AOT_FEASIBILITY.md) |
| `runtime-watch/` | Input case definitions (`cases.json`) for the nightly extreme-runtime watch job | [QA.md](../docs/internal/QA.md#33-runtime-watch-extreme-cases-nightly) |
| [DocRender/](DocRender/README.md) | Pure-C# deterministic mesh/tet/poly PNG renderer and code-snippet synchronizer for tutorials and showcases | [DocRender/README.md](DocRender/README.md) |

---

## CI & QA Scripts (`tools/*.py`)

Each script has matching unit tests (`tools/test_*.py`) run in CI (`test_local_bench.py` and `test_real_sample.py` are run by hand).

| Script | Purpose |
|---|---|
| `real_sample.py` | Seeded sample of USGS 3DEP elevation windows and Thingi10K meshes, fetched outside the repository; used by `real-data-run.yml` |
| `local_bench.py` | Runs a real-data measurement on your own Linux / WSL machine with the workflow's scripts | [LOCAL_BENCH.md](LOCAL_BENCH.md) |
| `ci_scope.py` | Determines from changed files whether a PR must run library suites, `g3cli`, or Windows benchmark checks |
| `gate_check.py` / `gate_files.txt` | The list of gate/rule files; `review_triggers.py` names checklist class 13 for a diff that changes one (QA.md 2.8a) |
| `review_triggers.py` | Matches a git diff against fault-class triggers in [docs/internal/REVIEW_CHECKLIST.md](../docs/internal/REVIEW_CHECKLIST.md) |
| `new_tests_on_base.py` | Runs newly added test methods against the base branch library to verify regression/bugfix coverage |
| `trx_durations.py` | Inspects `.trx` test logs to enforce the 5 s / 10 s test-time rules and `SLOW_BACKLOG.txt` |
| `changed_line_coverage.py` | Checks coverlet reports for changed executable C# lines in the weekly coverage workflow |
| `blame_summary.py` | Summarizes in-flight tests when a blamed `dotnet test` run hangs or crashes |
| `runtime_watch.py` | Times known extreme boolean/wrap cases per `master` commit to detect runtime regressions |
| `schedule_guard.py` | Prevents duplicate/stale daily runs across scheduled workflows (`nightly`, `coverage`) |
| `certificate_hand_mutants.py` | Applies hand-crafted mutants to validate the certifying checker of `ExactMeshBoolean` |
| `check_docs.py` | Validates Markdown conflict markers, relative links/anchors, index completeness, user-doc table widths and ratcheted paragraph lengths, and `docs/` root hygiene |
