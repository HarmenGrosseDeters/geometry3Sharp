# Roadmap

Open topics at a glance: [OPEN_TOPICS.md](OPEN_TOPICS.md) (one line per open item; this page and `roadmap/` hold the direction, milestones, and history).

## How to use this file

- This index holds status only: the direction, what runs now, what waits on the owner, what is queued, and what is done, one to three lines per item with a link.
- Details, numbers, and history live in the subpages under [roadmap/](roadmap/). Each subpage starts with a short header, then "Open" (what is still open, with owner decisions and dates), then "Done / history" (the record).
- Decisions are recorded with their date and "owner", e.g., "owner 2026-11-29".
- When an item changes status, update its line here and its subpage in the same PR. Keep status text in the PR, not in the roadmap (see [Session limits](#session-limits)).

Subpages: [exact-boolean.md](roadmap/exact-boolean.md), [meshing2d.md](roadmap/meshing2d.md),
[terrain.md](roadmap/terrain.md), [alpha-wrap-and-repair.md](roadmap/alpha-wrap-and-repair.md),
[parameterization-geodesics.md](roadmap/parameterization-geodesics.md), [platform.md](roadmap/platform.md),
[sources-surveys.md](roadmap/sources-surveys.md), [research.md](roadmap/research.md),
[hotspots.md](roadmap/hotspots.md), [history.md](roadmap/history.md).

## Direction

geometry3Sharp is the only broad, permissively licensed (Boost) geometry library for .NET. C# is the language of Unity, Rhino/Grasshopper, Revit, and many desktop apps, and none of them has an equivalent of libigl, CGAL, or geometry-central.

The goal of this fork: a **geometry platform that coding agents (and people) can build domain apps on**, rather than an app. That puts some things first:

1. **Robustness over breadth.** Exact predicates, deterministic results, clear result codes instead of silent failures or exceptions. Every change comes with tests; regressions are measured (e.g., Thingi10K repair and boolean benchmarks).
2. **A discoverable API.** XML docs on public classes, compiled tested examples per operation, consistent patterns (options object, `Compute()`, result with status).
3. **A headless layer.** A CLI / MCP server (`g3cli`) that exposes the operations on mesh, 2D, and terrain files with structured JSON output.
4. **Modern build, wide reach.** `net10.0` plus `netstandard2.0` (Unity, .NET Framework), CI. No public NuGet package is planned (owner 2026-11-16).
5. **Licenses.** Keep the Boost license. Port only from MIT / Apache / BSD sources (e.g., Manifold, geometry-central, Geogram), never from GPL code (CGAL, parts of TetWild). Sources are listed in [SOURCES.md](SOURCES.md).

**Depth over breadth (owner 2026-11-10):** round off the existing features first; a new topic only with a synergy with an existing one. The boolean speed stop of 2026-11-16 was lifted completely by the owner on 2026-11-29.

Relation to upstream: stay public-API compatible with `1.0.324`, which existing users depend on (enforced on `dotnet pack`). Upstream's `dotnet8` branch has breaking changes (it removes the `float` types); useful parts (e.g., USD) can be taken over selectively.

## Now

Status on **2026-12-05 (Berlin)**, after merges up to `#2165`. See [OPEN_TOPICS.md](OPEN_TOPICS.md) for the live item-by-item board and [roadmap/history.md](roadmap/history.md) for the November 2026 milestone log.

- **Exact Boolean & Multi-Material Pipeline** (speed stop lifted 2026-11-29):
  - Merged: attribute/provenance propagation (`#1764`), `SolidBooleanPipeline.Verification` v2 (`#1760`), `BatchUnion` (`4A-2`), agent-native `Diagnose()` / remediations & `g3cli`/MCP tools (`#1923`, `#1959`), differentiable volumetric CSG (`BooleanVolumeGradient` `M1`/`M2`/`SE(3)` + `SkipMeshOutput`: `#1755`, `#1810`, `#1900`, `#1958`), Stage 3A cell-graph DFS (`#1964`), Stage 3B `ExactMeshPartition` (`#2017`), `ToleranceBandBoolean` (`#2138`), and Stage 5 coplanar speedups (`#2111`, `#2122`, `#2133`, `#2154`).
  - Active PRs: `ExactMeshPartition` coupled multi-sheet rounding escalation (`#2148`), `PolyhedralCutCellMesher` (`#2139`), and Stage 5 parallelization (`#2171`, `#1630`). [exact-boolean.md](roadmap/exact-boolean.md), [boolean-speed-program.md](plans/boolean-speed-program.md)
- **Stabilisation, Fuzzing & Contract Audits (`#1786`):**
  - Guide-claims contract audits (`docs/qa/guide-claims.md`) merged across terrain, file formats, remeshing, contouring, geodesics, analysis, 2D/tet meshing, Clipper2, and getting started.
  - Pipeline fuzzer and nightly metamorphic hunts are active; open 20 s / defect findings are tracked as GitHub issues (`#2114`, `#2127`, `#2134`, `#2135`, `#2142`, `#2145`, `#2158`) and in [OPEN_TOPICS.md](OPEN_TOPICS.md).
- **Repair, Wrapping & Offsets:**
  - Merged: `MeshAlphaWrap.SnapToInput` (`#1988`), sharp-feature pass K corners (`#2105`), `g3cli passage_wrap` (`#2100`), `MeshMiteredOffset` convex inward inset (`#2022`), `MeshRobustRepair` cluster repair (`#1930`), open-sheet handling (`#1983`, `#2010`, `#2011`), needle volume guard (`#2001`), and capped-volume orientation (`#1994`).
  - Active PR / open work: `PassageWrap` Steiner-capacity refusal (`#2169`); `MeshMiteredOffset` follow-ups (`#1806`, `#2062`, `#2080`, `#2114`, `#2145`). [alpha-wrap-and-repair.md](roadmap/alpha-wrap-and-repair.md)
- **Polyhedral Geodesics & Meshing:**
  - Active PRs: `PolyhedralGeodesicDistance` far-translated plane rule (`#2093`, `#1965`) and window-scan skip (`#2151`); `QualityMesh2` input-angle exemptions merged (`#2165`; docs follow-up `#2170`), coarsening frontier `#2132` merged, `#1990` open. [meshing2d.md](roadmap/meshing2d.md), [parameterization-geodesics.md](roadmap/parameterization-geodesics.md)
- **Platform, .NET 11 & Documentation Hygiene:**
  - `.NET 11` compatibility probed (`#2160`, [DOTNET11_COMPATIBILITY_2026-12.md](research/DOTNET11_COMPATIBILITY_2026-12.md)); decision recorded in `#2172` (library-owned correctly rounded conversion on every runtime as a Tier-L PR, then the `.NET 11` CI leg).
  - Test-time cleanup (`#1928`) ongoing in slices (`#2124`, `#2143`, `#2162` merged).
  - User-facing documentation currency & readability cleanup in progress (`#2034` merged; `#2036` paragraph-length ratchet, `#2166`, `#2167`, `#2168` open). [platform.md](roadmap/platform.md)

## Open decisions (owner)

Checked on **2026-12-05**.

- **Branch deletion (decided, owner action pending; [plan #1252](plans/platform-delete-merged-branches.md)):** the coordinator lists merged/superseded remote branches and the owner deletes them (owner 2026-11-17; sessions cannot delete branches; `runs/*` data branches stay).
- **Exact pipeline review ideas (`#2153`):** items 8–11 (rigid patch translation after `#2148`, exact-coordinate chaining, small-cell agglomeration, Steiner-free tet export) are parked pending owner go / caller demand.
- **Who takes over `#2139` and `#2148`** (their author has no budget left): owner decision.
- **Pilot-to-production inventory (`#1774`):** optional follow-ups (e.g., running-error-bound / parallel reduction for `BooleanVolumeGradient` moments, `SymbolicTaylor` Stage-1.5 filter) wait on owner prioritization.

Standing rules (not pending): a Phase 5 item that is not small goes to the owner first (owner 2026-11-03); each port from Geogram (BSD-3, may be read and ported, owner 2026-11-03) or another permissive library is a decision with an A/B ([sources-surveys.md](roadmap/sources-surveys.md#open)). Earlier recorded decision logs (2026-11-17, 2026-11-22) live in the topic subpages and [history.md](roadmap/history.md).

## Next / queued

- Land in-flight exact-pipeline PRs (`#2139`, `#2148`, `#2171`) and follow up on `#2153` items 3, 5–7 (balanced `ExactRational` sum audit, global work-budget review class, nightly fuzzing of new operations, exact-kernel cost table).
- `.NET 11` Tier-L rounding PR + `.NET 11` CI leg (per `#2172` / [platform-dotnet-11-migration.md](plans/platform-dotnet-11-migration.md)).
- Clear remaining `#1928` slow-test backlog and open 20 s / metamorphic defects (`#2114`, `#2127`, `#2134`, `#2135`, `#2142`, `#2145`, `#2158`).
- Complete remaining user-guide readability passes (splitting `booleans-and-imprint.md` into 3 guides after `#2036` + `#2166` merge, then tightening remaining guides one per PR).

## Later / research

- Exact Boolean 4.0 stages 1b–1c (materialized provenance) and EMBER lever 2: parked pending a concrete caller ([exact-boolean.md](roadmap/exact-boolean.md#after-30-owner-2026-11-16)).
- Meshing2D research (Terminator, matched shells, grading placement, Chew-2, `.poly` crossing groups): parked until a use case ([meshing2d.md](roadmap/meshing2d.md#open)).
- Terrain extensions (slope envelope beyond R1, berms, GeoTIFF, sector polygons, internal quadtree uses): parked ("later", owner 2026-11-17; [terrain.md](roadmap/terrain.md#open-for-the-future-2026-11-15)).
- Tet P4(c) input-conforming CDT and P3 follow-ups (boundary sizing, curvature size field, target count): parked / on demand ([TET_MESHING.md](design/TET_MESHING.md)).
- Dual contouring coarse-first construction (opt-in sparse grid with implicit bounds): unscheduled ([DC_ADAPTIVE_SIMPLIFICATION.md](design/DC_ADAPTIVE_SIMPLIFICATION.md)).
- Plane-based boolean kernel (EMBER / octree-BSP): re-examined 2026-11-19 ([PLANE_BASED_KERNEL_STUDY_2026-11.md](research/PLANE_BASED_KERNEL_STUDY_2026-11.md)) — no-go (owner 2026-11-19).
- Hard open problems, Phase 5 research candidates, Z3 SMT checks, and unread permissive sources: [research.md](roadmap/research.md), [sources-surveys.md](roadmap/sources-surveys.md), [hotspots.md](roadmap/hotspots.md).

## Done

- **Phase 1 — Foundation** (targets `net10.0`/`netstandard2.0`, CI, PLY/3MF/glTF I/O, compiled examples). [history.md](roadmap/history.md#phase-1-foundation)
- **Takeover of abandoned work, stages 0–3 (2026-10-31).** [history.md](roadmap/history.md#stages-0-to-3)
- **Exact Boolean 1.0 (2026-11-01), 2.0/2.1 (2026-11-11), and 3.0 (2026-11-18).** [exact-boolean.md](roadmap/exact-boolean.md)
- **Alpha Wrap 2.0 (2026-11-09), 3.0 (2026-11-18), `SnapToInput` (`#1988`), and feature-pass K corners (`#2105`).** [alpha-wrap-and-repair.md](roadmap/alpha-wrap-and-repair.md)
- **Reducer / Remesher 2.0 (2026-11-09), Phase 2 safe preset (`#1085`), `RemeshQualityPass`, `CertifiedRemesher`, and `QuadRemesher` stages 1–5.** [alpha-wrap-and-repair.md](roadmap/alpha-wrap-and-repair.md), [QUAD_REMESHING.md](design/QUAD_REMESHING.md)
- **Phase 3 — Parameterization & Geodesics** (UV atlas, BFF/ARAP/SLIM/Spectral/FoldoverFree, `IntrinsicTriangulation` + integer coordinates `#1311`, heat/exact polyhedral geodesics, FlipOut paths & Bezier curves). [parameterization-geodesics.md](roadmap/parameterization-geodesics.md#done--history)
- **Phase 4 — CLI / MCP (`g3cli`), analysis metrics, Clipper2 vendored 2.0 (`#851`), browser demos (`demos/G3Demos`).** [platform.md](roadmap/platform.md)
- **2D Meshing & Quadtree** (M1–M3, snap/decimal grids, `MaxAngle` + coarsening, loose quadtrees), **Terrain phase 1** (`TerrainGridTin`, `TerrainSlopeDesign`, `TerrainCellVolumes` + 3D blocks, `TerrainSafetyLines`). [meshing2d.md](roadmap/meshing2d.md), [terrain.md](roadmap/terrain.md)
- **Contouring, Offsets & Lattices** (`DualContouring` `ExactHermite`, `MeshOffset`, `MeshMiteredOffset`, `ContourLoftStack`, `TpmsLattice`, `TwoLevelMarchingTetrahedra`), **Tet Meshing** (stages 1–2, P1–P3, P4a/b). [history.md](roadmap/history.md)
- **Exact Boolean Next-Phase (2026-11-29 to 2026-12-05):** provenance/attributes (`#1764`), `SolidBooleanPipeline` Verification v2 (`#1760`) + `BatchUnion` + `Diagnose`/MCP (`#1923`, `#1959`), differentiable volumetric CSG + `SkipMeshOutput` (`#1810`, `#1900`, `#1958`), `ExactMeshPartition` (`#1964`, `#2017`), `ToleranceBandBoolean` (`#2138`). [history.md](roadmap/history.md)

## Session limits

- At most 5 implementation sessions at once in the cloud, of which at most 2 large (tier L; [AGENT_WORKFLOW.md](AGENT_WORKFLOW.md) section 6), plus **one review session** that only reviews (independent reviews with `REVIEW_CHECKLIST.md`, bounds reviews, re-running numbers) and writes no production code. The owner's local work does not count. Each session has its own worktree and one PR-sized topic.
- **Budget pause (owner 2026-12-01, in force):** worker sessions are paused; reviews, one Sonnet session at a time and
  review subagents continue. It overrides the suspension of the caps below while it lasts.
- **Suspended (owner 2026-11-12) / caps ignored (owner 2026-11-22):** the session count caps and usage warnings are suspended/ignored (overriding the usage-limit stop rule of [AGENT_WORKFLOW.md](AGENT_WORKFLOW.md) section 8); the coordinator still keeps one PR-sized topic per session and keeps parallel sessions off the same production files.
- The bottleneck is review, serial merges, and mutation runners: a session whose PR waits for review does not start the next PR-sized topic in a mutated file.
- Merges are serial because many PRs touch shared index files (`docs/ROADMAP.md`, `docs/OPEN_TOPICS.md`, `docs/QA.md`, `docs/SOURCES.md`, `docs/OPERATIONS.md`). Keep status text in the PR, not in the roadmap.
- Full local CI and every timing or memory measurement run alone on the machine so load does not skew time limits or timings.
