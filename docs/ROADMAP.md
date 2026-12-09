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

Status on **2026-12-08 (Berlin)**, after merges up to `#2437`. See [OPEN_TOPICS.md](OPEN_TOPICS.md) for the live item-by-item board and [roadmap/history.md](roadmap/history.md) for the milestone log.

- **Exact Boolean & Multi-Material Pipeline** (speed stop lifted 2026-11-29):
  - Merged: attribute/provenance propagation (`#1764`), `SolidBooleanPipeline.Verification` v2 (`#1760`), `BatchUnion` (`4A-2`), `Diagnose()` and `g3cli`/MCP tools (`#1923`, `#1959`), differentiable volumetric CSG (`#1755`, `#1810`, `#1900`, `#1958`), Stage 3A/3B (`#1964`, `#2017`), `ToleranceBandBoolean` (`#2138`), `PolyhedralCutCellMesher` (`#2139`), the coupled multi-sheet rounding escalation (`#2148`), and Stage 5 (`#2171` parallel, `#2188` `LinearCoplanarPairs` on by default, `#2185`, `#2300` pair path per plane, closing `#2293`).
  - `#1630` rounding: levers O2 (`#2372`), O3a (`#2385`), O3c (`#2394`), the budget law (b2) (`#2402`, closes `#2380`), the canonical hub order (option A, `#2407`) and O3b step 1, the hub contraction in one query (`#2412`, `#2415`: rounding at 7680 slices 5.38 to 3.12 s, run identical) are merged. O3b option (A) chosen and the O3b track parked after step 1 (owner 2026-12-08); the options note `#2378` is closed as superseded. Rounding at the budget of `#1047` / `#1630` (the 2026-11-19 documented tail of `#1047` stands; on 2026-12-08 the owner asked for a lever comparison, analysis only, B2): the benchmark mode `defect-clusters` (`#2436`) reports the defects the rounding leaves as clusters; B2 writes the lever note next.
  - `#2371` is closed: the once-per-mesh Antipodal winding tree (`#2384`), the tiny-ratio exit of `CoreMath.Atan2` (`#2390`) and the skip of the redundant L2 ray (`#2401`). Also merged: patch cell-graph classification for closed binary booleans (`#2323`), the `ExactInterval` filter and balanced `ExactRational.Sum` in `ExactMeshPartition` (`#2379`, `#2153` item 3), the rescaled-path A1 proof of `ExactWindingCache` (`#2387`, `#1427` closed), `ExactPlanarSimplify` levers (`#2400` for `#2230` / `#2257`, `#2395` for `#2232`) and the reuse of the `ExactResolveMaxPairs` pair list (`#2398`, `#2359`).
  - Valque-Lazard 2025 comparison (`#2414`, [SAFE_ROUNDING_THINGI10K.md](perf/SAFE_ROUNDING_THINGI10K.md), owner 2026-12-08: measure on all 4,476 self-intersecting Thingi10K models): `MeshRobustRepair` with `SafeRounding` on cleans 4,439 of the 4,474 loaded models and returns no result with defects (off: 4,411 clean, 63 failed); a fresh comparison with Manifold and CGAL follows after `#2423` and `#2426` merge (owner 2026-12-08).
  - `#2409` (`ExactMeshBoolean` on Thingi10K 55928 and 1087141) goes lever by lever, each a bit-identical PR (coordinator 2026-12-08): lever 3 (skip `patch_winding` without a closed mesh, `#2420`), lever 1 (strict same-patch carry, `#2426`) and lever 2 (strict early exit of the 20-ray retry, `#2449`) are merged; then levers 5, 4. The 55928 size exception goes to the owner after levers 1-4. `ExactPlanarSimplify` minimum-degree order (`#2419`, `#2230` / `#2257` Step B; the triangle and vertex order change is accepted, owner 2026-12-08, precedent `#2326`) is merged and closes `#2257`; `#2461` (`#2230` Step 1, hub-star self pairs) is open. [exact-boolean.md](roadmap/exact-boolean.md), [boolean-speed-program.md](plans/boolean-speed-program.md)
- **Stabilisation, Fuzzing & Contract Audits (`#1786`):**
  - Guide-claims contract audits (`docs/qa/guide-claims.md`) merged across terrain, file formats, remeshing, contouring, geodesics, analysis, 2D/tet meshing, Clipper2, and getting started.
  - Robustness audit batches B, C and D of upstream classes merged (`#2342`, `#2364`, `#2418`, rows R44-R64 of [ROBUSTNESS_SWEEP.md](ROBUSTNESS_SWEEP.md)); R31 (`#2458`), R37 (`#2440`), R40 (`#2453`) and R65 (`#2455`, `#2463`) are merged; `#2421` (Dijkstra R66-R68) and `#2460` (R60/R62 tails) are open. Pipeline fuzzer and nightly metamorphic hunts are active; open 20 s / defect findings are GitHub issues (`#1047`, `#2142`, `#2226`, `#2359`, `#2363`, `#2409`, `#2427`, `#2429`-`#2432`; `#2344`, `#2345` and `#2355` are closed 2026-12-08) and rows in [OPEN_TOPICS.md](OPEN_TOPICS.md).
- **Repair, Wrapping & Offsets:**
  - Merged: `MeshMiteredOffset` seam-preserving coplanar cleanup (`#2178`), the exact 2-chain shared-wall cancellation (`#2296`), `!hasBackStop` and the work-frame origin (`#2330`, closing `#2213`, `#2214`), `EmitScaled` fan-diagonal fix (`#2368`); `MeshOffset` closing of a star prism (`#2192`); `MergeCoincidentEdges`/`MeshAutoRepair` hardening (`#2184`) and `LiepaHoleFill` (`#2181`); `MeshRobustRepair` tiny-component pass (`#2305`), the `ExactResolveMaxPairs` gate record (`#2376`), the certified empty-rest solid-angle cover for the volume IoU (`#2425`, `#2142` lever 2a) and the timing of the work after the stages (`#2435`, `#2432` step 1); alpha-wrap speed levers for `#2226` (`#2332`, `#2340`, `#2356`); the `Remesher` projection quality floor `ProjectionQualityFloor` 1e-9 (`#2304`, closes `#2303`) and the thin-cylinder test (`#2411`, `#2404`); opt-in `RescueCompoundPasses` (`#2374`, `#2362`).
  - Owner decisions 2026-12-08: `#2362` compound rescue on by default, guarded to at most 4 remaining bad tetrahedra (PR `#2434`); `#1806` option C (`#2428`, closed) not built, the cubic Inward growth is diagnosed first; `#2359` re-measured (1087143 rotated 289 s, the 2.3 h no longer reproduce), Stage 1 of tighter bounding volumes for long thin triangles approved.
  - Merged since the refresh: zip-strip drift (`#2373`, closes `#2355`), the coplanar-cleanup lock-and-retry (`#2416`, closes `#2345`), `RescueCompoundPasses` default 4 guarded by `RescueCompoundMaxBadTets` 4 (`#2434`, closes `#2362`), `Reducer` levers S1 and S2 of `#2226` (`#2423`, `#2450`) and the opt-in localized replay (`#2452`, `#2429` / `#2226`), tighter bounding volumes for long thin triangles (`#2448`, `#2359` Stage 1). Open PRs: `#2424` (`#2299`), `#2459` (strategy note). Open issues: `#2363`, `#2359`, `#2299`, `#2142`, `#2226`, and the `MeshRobustRepair` time findings `#2427`, `#2429`-`#2432`. [alpha-wrap-and-repair.md](roadmap/alpha-wrap-and-repair.md)
- **Meshing, Quad & Geodesics:**
  - 2D: the `QualityMesh2` input-angle exemptions, `halfCot` cap and (2,1) coarsening push are merged (`#2165`, `#2187`, `#2182`); the CDT speed track (`#2220`) merged M1/M2 levers (`#2306`, `#2329`, `#2337`, `#2349`, `#2358`, `#2366`, `#2367`); the serial-`Build` locality levers (`#2447`, lever B) and the `QualityMesh2` coarsening fast paths (`#2413`, bit-identical, 1.46-1.64x end to end on 200k) close `#1990` (closed 2026-12-08); the next bit-identical `#2220` lever is named to the coordinator first, and option C waits for the owner.
  - Quad: `QuadRemesher` closes the holes where extraction fails (`QuadHoleFill`, `#2382`, option A of `#2338`; `#2338` closed) after the I1-I4 checker (`#2361`); the dependence on the ids of an equal input is documented (`#2396`, `#2339` closed). `#2399` (holes of 23+ sides stay refused) is parked and closed as not planned (owner 2026-12-08).
  - Tet: the P3 follow-ups are done (`#2274`, `#2321`, `#2348`, `#2360`; `#2258` closed).
  - Geodesics: `PolyhedralGeodesicDistance` far-translated plane rule 4' (`#2093`) and the window-scan skip (`#2151`) are merged. [meshing2d.md](roadmap/meshing2d.md), [parameterization-geodesics.md](roadmap/parameterization-geodesics.md)
- **Platform, CI & Documentation Hygiene:**
  - `.NET 11`: the library-owned correctly rounded conversion (`#2333`) and the `.NET 11` CI leg (`#2351`) are merged (`#2261`, `#2357` closed); `global.json` pins the SDK to 10.0.x (`#2346`).
  - CI: Stryker retired (`#2347`); the net10.0 tests of the job `linux` run in three legs (`#2388`, rebalanced by `#2393`); the CI audit cuts are merged (`#2397`, owner 2026-12-08: `isolated` and `time-rule` only on master batches, path gates, `new-tests-on-base` only with `bugfix`; [qa/ci-and-gates.md](qa/ci-and-gates.md) 2.19); the shorter local check before ready is in CLAUDE.md (`#2386`).
  - Test-time cleanup (`#1928`) continues in slices (`#2317`, `#2322`, `#2325`, `#2327`, `#2334`, `#2336`, `#2370`, `#2375`, `#2381`, `#2389`, `#2406`); `REVIEW_CHECKLIST` class 13 leaves the `DeterministicApis.txt` site registrations to the coordinator (`#2392`, owner 2026-12-08). User-facing documentation cleanup (`#2034`, `#2036`, `#2166`-`#2168`) is merged. [platform.md](roadmap/platform.md)

## Open decisions (owner)

Checked on **2026-12-08**. The decisions below are the ones the coordinator has put to the owner, with the question; the week plan ([plans/week-2026-12-08.md](plans/week-2026-12-08.md) section 3) lists when each becomes ready.

- **Branch deletion (decided, owner action pending; [plan #1252](plans/platform-delete-merged-branches.md)):** the coordinator lists merged/superseded remote branches and the owner deletes them (owner 2026-11-17; sessions cannot delete branches; `runs/*` data branches stay).
- **Exact pipeline review ideas (`#2153`):** items 8-11 (rigid patch translation (`#2148` is merged), exact-coordinate chaining, small-cell agglomeration, Steiner-free tet export) are parked pending owner go / caller demand.
- **Pilot-to-production inventory (`#1774`):** optional follow-ups (e.g., running-error-bound / parallel reduction for `BooleanVolumeGradient` moments, `SymbolicTaylor` Stage-1.5 filter) wait on owner prioritization.
- **Output-changing levers, each ready after its lane's measurement:** `#2220` option C (2D Delaunay fixed-K D&C: accept a different triangle slot order above 16,384 points); `#2226` (adaptive window, heap arity, a raw-triangle budget or a size exception, after S1-S3 and C3/C4/C1); `#2409` for 55928 (a size exception or a pieces budget, after levers 1-4); `#2426` only if its lemma can be neither proved nor guarded (an output difference inside the undecided band); R65 (3D distances above 1e-4 rad: the behaviour of the upstream class); rounding at the budget (`#1047`, `#1630`): which lever to build after B2's lever note, region-at-once retriangulation being an owner topic.

Standing rules (not pending): a Phase 5 item that is not small goes to the owner first (owner 2026-11-03); each port from Geogram (BSD-3, may be read and ported, owner 2026-11-03) or another permissive library is a decision with an A/B ([sources-surveys.md](roadmap/sources-surveys.md#open)). Earlier recorded decision logs (2026-11-17, 2026-11-22) live in the topic subpages and [history.md](roadmap/history.md).

## Next / queued

- Exact pipeline: `#2409` levers 5 and 4 (levers 1-3 are merged), `#2461` (`#2230` Step 1) and the follow-ups of `#2153` (item 3 is merged with `#2379`; items 5-7 are done or merged, item 6 is the nightly fuzzing of the cut-cell mesher; the cut-cell checks of `#2410` are merged). The O3b track of `#1630` is parked after step 1 (owner 2026-12-08; the two parked levers are worth about 0.6-0.8 s (step 1b) and about 0.8 s (step 2) at 7680 slices, recorded in the `#2378` closing comment).
- Wrap and repair levers: `#2226` S3 and C3/C4/C1 packed (S1 `#2423` and S2 `#2450` are merged); `#2359` Stage 2 (`DMeshAABBTree3` splits) after Stage 1 (`#2448`, merged) is measured; the `MeshRobustRepair` time findings `#2427`, `#2429`-`#2432`; `#2429` (solidify; the opt-in replay `#2452` is merged).
- Offsets and terrain: on 2026-12-08 the owner asked for a strategy review of the whole `MeshMiteredOffset` class first (design note `docs/design/MITERED_OFFSET_STRATEGY.md`, lane G4); single fixes pause except `#2373` and `#2416` (both merged 2026-12-08). Next: the strategy note `#2459`, `#2424` (`#2299`), the `#1806` diagnosis, `#2363`. `#2344` is closed (`#2417`, `#2422`).
- `.NET 11` is done (`#2333`, `#2351`); what remains is watching the `.NET 11` leg on the master batches ([platform-dotnet-11-migration.md](plans/platform-dotnet-11-migration.md)).
- Clear remaining `#1928` slow-test backlog and open 20 s / metamorphic defects (`#2142`, `#2226`, `#2299`, `#2359`, `#2363`, `#2409`, `#2427`, `#2429`-`#2432`; `#2344`, `#2345`, `#2355` are closed); the `#2363` fix follows as 3 PRs after `#2416` (merged; coordinator 2026-12-08). A fresh thingi-pairs run (ours vs Manifold and CGAL) after `#2423` and `#2426` (both merged; owner 2026-12-08); the `abc-pairs` class of `BooleanComparison` (`#2466`) is merged.
- Complete remaining user-guide readability passes (splitting `booleans-and-imprint.md` into 3 guides after `#2036` + `#2166` merge, then tightening remaining guides one per PR).

## Later / research

- Exact Boolean 4.0 stages 1b–1c (materialized provenance) and EMBER lever 2: parked pending a concrete caller ([exact-boolean.md](roadmap/exact-boolean.md#after-30-owner-2026-11-16)).
- `QuadRemesher` large lost regions (`#2399`, holes of 23+ sides): parked, closed as not planned (owner 2026-12-08).
- Meshing2D research (Terminator, matched shells, grading placement, Chew-2, `.poly` crossing groups): parked until a use case ([meshing2d.md](roadmap/meshing2d.md#open)).
- Terrain extensions (slope envelope beyond R1, berms, GeoTIFF, sector polygons, internal quadtree uses): parked ("later", owner 2026-11-17; [terrain.md](roadmap/terrain.md#open-for-the-future-2026-11-15)).
- Tet P4(c) input-conforming CDT and P3 follow-ups (boundary sizing, curvature size field, target count): parked / on demand ([TET_MESHING.md](design/TET_MESHING.md)).
- Dual contouring coarse-first construction (opt-in sparse grid with implicit bounds): unscheduled ([DC_ADAPTIVE_SIMPLIFICATION.md](design/DC_ADAPTIVE_SIMPLIFICATION.md)).
- Plane-based boolean kernel (EMBER / octree-BSP): re-examined 2026-11-19 ([PLANE_BASED_KERNEL_STUDY_2026-11.md](research/PLANE_BASED_KERNEL_STUDY_2026-11.md)) — no-go (owner 2026-11-19).
- Showcase examples (ideas, owner 2026-12-09; once the current feature work is done): end-to-end pipelines that use as much of the library as possible (dogfooding: every rough edge becomes an issue) and ship as a guide plus a compiled example in `docs/examples/`, procedural data only. Each stage must give a clean result (`NotCleanReason`), and the whole pipeline is checked over `Similarity.All()` and permuted input. A design note comes first.
  - **Site model:** DEM points and breaklines to a 2.5D CDT terrain, road and building pad with slopes (`TerrainSlope`), cut and fill volumes from exact booleans of the existing and design terrain, extruded buildings, a printable shell (`MeshMiteredOffset`, `TpmsLattice`, `MeshRobustRepair`) exported as 3MF/glTF, optionally a tet mesh of the ground. Shows UTM coordinates, mixed scales and exact volumes.
  - **Lightweight part:** a procedural bracket shelled by an inward mitered offset, a TPMS lattice infill, exact booleans, a tet mesh for FEM, a quad remesh for CAD export and a reduced preview.
- Tutorial series "then and now" (idea, owner 2026-12-09): our own tutorials in `docs/guides/tutorials/` on the topics of the upstream gradientspace g3Sharp posts (mesh creation and spatial queries, simplification, merging meshes with signed distance fields, voxels and winding numbers, `DMesh3`, implicit modelling, remeshing with constraints, point sets with fast winding numbers). Each runs the same input through the old and the new route (eg the SDF merge against exact booleans) with measured differences; own text and compiled examples, links to the originals, no copied text.
- Game example (idea, owner 2026-12-09): a small "tunnel digger" in the browser demo stack (`demos/G3Demos`, Blazor WebAssembly + three.js): digging by boolean subtraction, lined tunnels (offset), a navigation mesh from 2D CDT, runtime LOD (`Reducer`). Measures what runs interactively in WebAssembly (AOT on/off, single-threaded) and whether results match the desktop bit for bit. A Unity integration example (`G3_USING_UNITY`) is a possible follow-up.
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
