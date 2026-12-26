# Documentation Hub

Welcome to the documentation for **geometry3Sharp** (`HarmenGrosseDeters/geometry3Sharp`). Use the sections below to jump straight to the right page for your task.

---

## For Library Users

| Document | Purpose |
|---|---|
| [../README.md](../README.md) | Overview, quickstart, build targets, file formats, and feature summary |
| [OPERATIONS.md](OPERATIONS.md) | Master task-to-class index linking all topic guides and compiled examples |
| [guides/getting-started.md](guides/getting-started.md) | Project file (`geometry3Sharp_netstandard.csproj`), targets, `g3` vs. `gs`, `DMesh3` conventions |
| [examples/](examples/) | Compiled, test-verified C# examples (`DocExamplesTests.cs`) for the main operations |
| [UPSTREAM_CHANGES.md](UPSTREAM_CHANGES.md) | Categorized behavioral changes and bug fixes compared to upstream `geometry3Sharp 1.0.324` |
| [guides/upstream-history-and-tutorials.md](guides/upstream-history-and-tutorials.md) | Original Gradientspace tutorials, Unity interop (`G3_USING_UNITY`), and upstream credits |
| [guides/tutorials/README.md](guides/tutorials/README.md) | "Then and Now" tutorials comparing 1.0.324 and current fork routes with measured examples |
| [../addons/geometry3Sharp.Clipper2/README.md](../addons/geometry3Sharp.Clipper2/README.md) | Optional `geometry3Sharp.Clipper2` package for robust 2D polygon booleans, offsets, and Minkowski sums |

## For CLI & MCP Users

| Document | Purpose |
|---|---|
| [../tools/g3cli/README.md](../tools/g3cli/README.md) | Headless CLI (`g3cli`) entry guide, JSON/exit codes, and domain command docs (`tools/g3cli/docs/`) |
| [../tools/g3cli/docs/mcp-reference.md](../tools/g3cli/docs/mcp-reference.md) | MCP server (`g3cli mcp`) stdio protocol, client configuration, and agent workflow tips |

## Algorithm Papers

| Directory | Purpose |
|---|---|
| [algorithms/](algorithms/README.md) | One short paper per major algorithm: idea, steps, guarantees, limits, measured results |

## Sources, Tools & Test Results

| Document | Purpose |
|---|---|
| [sources/README.md](sources/README.md) | Domain catalogs of academic papers and permissive third-party sources ([SOURCES.md](SOURCES.md)) |
| [ROBUSTNESS_SWEEP.md](ROBUSTNESS_SWEEP.md) | Upstream robustness sweep findings (linked to `RobustnessSweepTests`) |
| [../tools/README.md](../tools/README.md) | Index of analyzers, predicate compiler, fuzzers, verification pilots, and CI scripts |
| [../benchmarks/README.md](../benchmarks/README.md) | Index of all performance, quality, and acceptance benchmarks |

## For Contributors & Coding Agents

Rules live in [CLAUDE.md](../CLAUDE.md) and [AGENTS.md](../AGENTS.md). Everything under `internal/` is working material of the project, not user documentation.

| Document | Purpose |
|---|---|
| [AGENT_WORKFLOW.md](internal/AGENT_WORKFLOW.md) | Tiered workflow (S/M/L), task briefs, independent review, and cost controls |
| [REVIEW_CHECKLIST.md](internal/REVIEW_CHECKLIST.md) | Fault-class review checklist and diff triggers (`tools/review_triggers.py`) |
| [qa/README.md](internal/qa/README.md) | Modular QA strategy, test tiers, mutation testing, coverage, fuzzing, and local SDK setup ([QA.md](internal/QA.md)) |
| [design/README.md](internal/design/README.md) | Categorized catalog of algorithm specifications, error-bound derivations, and design studies |
| [perf/README.md](internal/perf/README.md) | Measured performance analyses, profiling reports, and scaling studies |
| [research/README.md](internal/research/README.md) | Prior-art surveys, comparative studies (e.g. Geogram, plane-based kernels), and research reports |
| [ISSUE_CASE_FINDINGS.md](internal/ISSUE_CASE_FINDINGS.md) | Hard cases reproduced from external geometry-library issue trackers |
| [archive/README.md](internal/archive/README.md) | Historical records including English translations of the October 2026 upstream audit and predicate inventory |
| [OPEN_TOPICS.md](internal/OPEN_TOPICS.md) | Single-board overview of all currently open items, owner decisions, and documented limits |
| [ROADMAP.md](internal/ROADMAP.md) | Project direction, milestones, active work index, and session coordination rules |
| [roadmap/](internal/roadmap/) | Detailed domain roadmaps (`exact-boolean`, `alpha-wrap-and-repair`, `meshing2d`, `terrain`, `parameterization-geodesics`, `platform`, `research`, `sources-surveys`, `hotspots`, `history`) |
