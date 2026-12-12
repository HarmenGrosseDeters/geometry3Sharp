# Open work plan, state 2026-12-12 (Berlin, afternoon)

Read only, no runs. Sources: all 49 open issues (REST list, 2026-12-12), 3 open PRs (#2628, #2654, #2660), the project audit of 2026-12-12,
`docs/ROADMAP.md`, `docs/OPEN_TOPICS.md`, `docs/plans/week-2026-12-15.md` (draft) and the parked plans, `docs/design/MESH_OFFSET_NARROW_BAND.md` section 7,
data branch `runs/coordinator` (HANDOVER.md to 2026-12-12 06:50), project memory, the paper watchlist, the thread list.
Limits: issue validity is by the last comment I read; the data branch HANDOVER after 06:50 and thread contents were not re-read; I did not re-run anything.
Format per item: what / why (long-term first) / size (S <= 1 day, M a few days, L multi-PR or research) / owner-only (O) or not / dependency / source.
Prior-art lines are given where options exist.

## 0. Summary

- Capacity: about 50 PRs a day last week (393 merged Dec 5-12). The constraint is budget (94 % used, reset 22:51 Berlin) and review, not PR throughput. So the plan ranks by long-term value per Opus/runner hour.
- Biggest open risks to the library's claim "robust on real data": MeshOffset and MiteredOffset (31-75 % timeouts or non-ok), four modules with untriaged defect rates (hole fill, ARAP, biharmonic, heat geodesics), quad at 80.8 % vs the 99 % target, and the 20 s rule list.
- Biggest unlocked value: finishing the in-flight approved work (nesting rule #2628, sliver acceptance #2654, octree drop, narrow-band MeshOffset, boolean P1b/S2) before opening anything new.
- 12 items are proposed to close or drop (section 9).

## 1. In flight now (finish before new streams)

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2628 nesting rule, nonzero default | repair keeps the winding space; closes #2609 | S left | decided 12-12 | delta review, A/B, full-ci | #2628, HANDOVER 06:50 |
| CheckInsideOut opt-in (follow-up of #2628) | flips globally inside-out input first; approved | S | decided | #2628 merged | HANDOVER 06:50 |
| #2654 accept thin removed slivers (opt-in), MiteredOffset uses it | turns #2642 refusals into clean successes; bound ~1e-6 d approved | S-M | decided | exact review with hand mutants | #2654, memory 12-12 |
| #2660 real-data remesh/contour/slice2d (Clipper2, CDT snap rounding) | first real-data run of four never-tested modules | M | no (runner workflow already approved family) | draft; workflow needs owner OK if new | #2660, audit 2 |
| Thread "Test untested modules on real data" (review ready) | same as above, delivery | S | no | #2660 | thread list |
| Thread "Build boolean pair certificate and region simplify": P1/P1b, S2 above a region size | the only bounded boolean levers left (about -36 % total); #2311 | M-L | S2 default change owner-only if outputs differ | P1 measurement first | #2311, memory 12-12 15:08 |
| Mine demo water panel, TOMORROW 12-13 (click-to-place wells on terrain, pump capacity list, live metrics) | Harmen asked; wells/pumps are JSON/MCP only today | M | no | #2644, #2650 merged | memory 12-12 12:48 |
| G4 quad850 and G7 MeshOffset baseline benchmarks | paused for budget at ~40 %; resume after reset 22:51 | S each | no | budget reset | memory 12-12 15:15 |
| Thread "Test quad remeshing on Thingi10K" (review ready) | delivery of the 80.8 % result and air-thickness diagnostic | S | defaults decision (see 3) | - | thread list, #2535 |
| Thread "Check repair fidelity on Thingi10K" (review ready) | delivery; feeds #2602 close | S | no | - | thread list |
| Threads "Test procedural-only modules", "Fix STLWriter hang in WebAssembly", "Wöchentlicher Roadmap- und PR-Stand" (review ready) | per standing practice, resolve when delivered | S | no | check each | thread list |

## 2. Module defects found by real data, no fix yet (rank 1 of the audit)

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2655 ARAP: 97 % of runs end at MaxIterations, rigid motion of 6 handles not reproduced | decides library defect vs untuned oracle; shipped module with unexplained first result | M triage, then per finding | no | oracle thresholds first (documented accuracies, untuned) | #2655, audit |
| #2656 BiharmonicDeformation: translation not reproduced 5 % with Success, 20 LinearSolveFailed | a Success status that is wrong is the worst class | M | no | triage with #2655 | #2656 |
| #2657 MeshHoleFill: auto and minimal fillers return Ok with self-intersections in 12-58 % | same: wrong Ok; fillers are used inside repair | M | no | check the oracle first | #2657 |
| #2658 gyroid sheet NotResolved 17.5 %, ContouringFailed 0.3 % | contouring robustness; isomanifold stuffing (watchlist) is the prior art | M | no | watchlist paper read | #2658 |
| #2659 PolyhedralGeodesicDistance and heat: 32 timeouts at 300 s, enclosures inconsistent 3.5 % | oracle itself inconsistent = defect of the exact reference | M-L | no | merges with #2208/#2244 | #2659, #2208, #2244 |
| Plan: one Sonnet triage session per issue, rows already exist, no new runs. Prior art: libigl ARAP/biharmonic and Crane heat method as black boxes on runners are the references if triage shows a real gap (no reference run exists today; GPL-free choices only) | - | - | reference choice not owner-only unless licence | - | audit 3 |

## 3. Offsets (largest failure share of any shipped feature)

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2623 MeshOffset 15 % band-uncertified | honest BandDeviation (#2630 merged); tolerance stays half a cell (decided) | S docs + M | decided | - | #2623 |
| #2624 GridTooLarge at 0.5 % (65 of 600) via narrow-band sparse grid; coarser d/2 only opt-in | long-term fix is one sparse structure (OpenVDB does) | M-L | decided; section 7 items 1-5 of MESH_OFFSET_NARROW_BAND.md still open (below) | design merged (#2635) | #2624, design note |
| MESH_OFFSET_NARROW_BAND section 7 owner choices (5): MaxGridNodes meaning (recommend: stored nodes), status split (keep GridTooLarge/NotResolved), form of AllowCoarserCell (public field, d/2), retire dense path later (recommend after Thingi re-run), runtimes above 20 s (measure first). Prior art: OpenVDB, Frisken 2000 | each blocks the build PR | decision | **O** | - | design note section 7 |
| #2625 Inward NotResolved on 6 thin cases | SDF retry decided and merged (#2637); re-measure | S | no | re-run | #2625 |
| #2191 adaptive refinement at acute convex edges | keeps tips after closing; design only | M | design decision | after sparse grid | #2191 |
| MeshOffset Thingi10K re-run after #2635/#2637/#2630 | audit rank 2: numbers are stale | S (runner) | no | sparse grid PR | audit 4 |
| #2363 (8 nightly chains), #2599 (fin 0.84 d), #2640 (vertex at 0 d), #2641 (degenerate triangles), #2642 (slivers) | MiteredOffset refusals; #2642 resolved by #2654, #2640 has a known cause (shared wedge caps, PR #2589 merged) | M each, re-check first | no | #2654; 1 triage session re-runs the repro seeds | issues, memory |
| #1806 Inward n^3 blow-up at sharp cone tip; #2464 WaveSheet 30 s; #2062 sheet-rim design | 20 s rule or refusal on thin parts; octree drop (Inward default-on, #2643) may have changed #1806 | L | #2062 design **O** | re-measure after #2643 | issues |
| Outward octree drop: opt-in, off by default until a runner sweep shows benefit | decided 12-12 08:05 | S sweep | no | runner | memory |
| MiteredOffset Thingi re-measure after #2643 (Inward 0.05 was 74.5 % timeouts) | audit rank 2 | S (runner) | no | #2643 | audit |
| Cao et al. (Tencent) patent check before any offset-cull library PR | owner-only licence/IP | S | **O** | - | memory 12-11 19:04 |
| #2529 benchmark-ab follow-ups | tooling; item 1 done in #2646 | S | gate file edits **O** | - | #2529 |

## 4. Repair, wrap, solidify (20 s rule family)

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2427 umbrella (79 models above 20 s with SafeRounding) with #2429, #2430, #2431, #2432, #2359, #2226 | the only way to close the 20 s list; many are measure-only | L | size exceptions **O** | per lever, 10 % rule dropped | issues, week plan |
| #2429 solidify: KeepLocalAfterGrow default true is merged (#2603); re-measure | most of the 13-143 s cases | S (runner) | no | #2603 | #2429, HANDOVER |
| #2430 wrap + wrap.simplify 9-29 s inside repair | measure-only record, lever only if it passes tier rule | S | no | - | #2430 |
| #2431 exact path 21-45 s on 0.4-1M inputs; #2359 exact.resolve | structural; Stage 2 DMeshAABBTree3 splits after Stage 1 (#2448) measured | L | no | #2448 measurement | #2431, #2359 |
| #2432 final checks 26-63 s | partly changed by #2609/#2628 area; re-check and close or fix | S | no | #2628 | #2432 |
| #2226 alpha wrap pipelines up to 82 s | post-C1 runtime-watch re-measure, then size exception vs adaptive window | S + decision | **O** | one run | #2226, week plan |
| #2221 Repair 2.0 umbrella, #2229 Remesh 2.0 umbrella | long-term direction; step 0 only | L | no | real-data remesh run (#2660) | issues |
| Repair vs references: CGAL PMP repair never run; MeshFix (GPL black box) done | completes "state of the art" claim | M | licence OK given for MeshFix only; PMP is **O** if CGAL is run as black box | - | audit 3, memory |
| #2602 ExactResolve far from input on 54 models | explained (hole caps on open inputs): docs or close | S | no | - | #2602 |
| #2454 OrientedCopy flips cavity (215386) | probably covered by #2628; re-check | S | no | #2628 | #2454 |
| Region-level rounding spike (Brief 5) | parked by owner 12-11 (census: 2-3 of 4524 models) | - | parked | - | week plan |

## 5. Boolean and exact pipeline

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2409 55928 (~412 s) and 1087141 (~26 s): in-process A/B workflow for #2525 B1 footprint | memory stop rule hit by B2; B1 needs the A/B method | M | A/B workflow **O** | decision | #2409, #2525 |
| #2311 pair certificate (P1/P1b, S2) | see section 1 | M-L | S2 **O** if default output changes | - | #2311 |
| B2 "one global array filled in a counting pass" (untried idea after the memory stop) | +23 % peak on 55928 was GC effects, data only 1.8 % | M spike | no | cap 10 % | memory 12-11 16:29 |
| #1630 rounding at hubs (only `rounding` left, 95-180x above bound), #1047, #2478 | structural; handed to B2/#2311 | L | no | - | issues |
| #2230 box-tree self-joins on fan-capped cylinders | probably done by #2448/#2461; one-line re-check | S | no | - | #2230 |
| Boolean gap to Manifold (3.4-4.5x slower): decide goal vs "robustness is the product" | output-sensitive proxy failed; only a redesign closes it. Prior art: Manifold (parallel, no exactness), CGAL EPECK (exact, slower) | decision | **O** | re-profile (done 12-12) | audit 4 rank 3, reports/boolean-gap-reprofile |
| #2651 SolidBooleanPipeline forwards an error naming AllowOpenMeshes | API message correctness | S | no | - | #2651 |
| #2653 two rounding tests above 10 s | test-time rule violation; shrink per CLAUDE.md | S | no | - | #2653 |
| #1928 58 tests of 5 s or more | check against current trx; may be mostly done | S | no | - | #1928 |
| #2153 ideas list (items 8-11 parked) | umbrella | - | parked | caller | #2153 |
| #1774 pilot-to-production ports | optional BooleanVolumeGradient speedups | - | **O** prioritization | - | #1774 |
| Boolean vs CGAL on ABC, vertex-exact comparison | audit gap; only a sample vs CGAL exists | M (runner) | no | - | audit 2 |

## 6. Remesh, quad, meshing, geodesics

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| #2535 QuadRemesher: 66.7 % default, 80.8 % with RetryFinerScales + RetryAdaptedEdge, target 99 % | 163 failures: 46 below edge floor, 77 genus >= 4 or multi-component, cause unknown | L | defaults of the two opt-ins **O** (default change); stop only with a conceptual explanation (owner rule) | air-thickness diagnostic | #2535, audit |
| Quad: "cheaper closing step on the default quad path, 71 genus-0 models" | decided 12-11 | M | decided | - | memory 12-11 14:58 |
| Quad: QuadWild and commercial reference not run; prior art: QuadriFlow 70.2 %, Instant Meshes 22.1 % measured | completes SOTA claim | S (runner) | licence check if GPL | - | audit 3 |
| #2404 rim folds depend on pass count | decide: fix trajectory or pin pass count | S-M | no | - | #2404 |
| Remesher/Reducer on a real sample (20 meshes, 17/20 not clean) | audit rank 7 | S | no | #2660 | audit |
| #2208, #2244 geodesics thin strips and covering candidate | design decision on xi growth | M | design **O** | with #2659 | issues |
| Refresh dated comparisons: alpha wrap vs CGAL (Nov), tet vs fTetWild (40 meshes, Nov), 2D mesher vs reference, UV atlas vs xatlas (32 % not Success) | audit rank 6, about one runner hour each, would also feed README claims | S each | no | - | audit |
| Winding number vs libigl and the 1e-5 band | audit rank 8 | S-M | no | - | audit |
| CDT / Clipper2 on ALKIS parcels | audit rank 9 | M | data licence check | #2660 | audit |
| Contouring on ABC, TPMS on a real host, terrain vs PDAL | narrow use, lowest risk | S each | no | - | audit rank 10 |
| Tet P4(c), 2D meshing research, certified biharmonic, RDR 1b, DC coarse-first | parked by owner, need a caller | - | parked | - | OPEN_TOPICS section 4 |
| #2291 demos: library options not exposed | usability of the browser demos; pairs with mine demo | S-M | no | - | #2291 |

## 7. Papers (watchlist, assessed from summaries only)

| Paper | Use | Size | Note |
|---|---|---|---|
| 2612.06630 isomanifold stuffing | exact simplex/hyperplane cases; candidate for #2658 and MeshOffset contouring | M evaluation | read fully before any code (implement from paper only) |
| 2611.01593, 2611.17700 energy-stable MCF/Willmore flows | fairing that keeps triangle quality; new module candidate | M | "depth over breadth" rule: only with synergy (remesher, repair smoothing) |
| 2611.18708 TopSDF | topology-consistent SDF extraction, maybe | S read | MeshOffset |
| 2612.12154 polycube any genus | not a quad-99 % lever; future hex module only | - | drop for now |
| Plan: one Sonnet read-and-assess session for the first three, after the budget reset; output a note, no code | | | |

## 8. Showcases, tutorials, demos (ideas, owner 2026-12-09; "once current feature work is done")

| Item | Why | Size | Owner-only | Dependency | Source |
|---|---|---|---|---|---|
| Showcase A, site model in `docs/examples/`: DEM/breaklines to CDT terrain, TerrainSlope pads, exact cut/fill, buildings, printable shell (Mitered + TPMS + repair), 3MF/glTF, optional tet; checked over `Similarity.All()` | dogfooding: each rough edge becomes an issue; proves UTM/mixed scales; the real-terrain code (Geobasis) already exists in the mine demo | L | no | terrain plan parked 11-17 (GeoTIFF, berms) not needed for a first version | ROADMAP 90-94, terrain-slope-blocks plan |
| Showcase B, lightweight part: bracket, inward mitered shell, TPMS infill, booleans, tet for FEM, quad remesh | shows the pipeline for engineers; depends on offsets being robust, so after section 3 | L | no | #2654, #2643, quad | ROADMAP |
| Tutorial series "then and now" in `docs/guides/tutorials/` (directory does not exist; only `docs/guides/upstream-history-and-tutorials.md` lists 8 upstream posts): mesh creation and queries; simplification; remeshing with constraints; SDF/marching cubes; voxels and winding numbers; implicit modelling; DMesh3 deep dive; fast winding point sets | cheap, each is compiled and tested (docs/examples), lowers adoption barrier; good Haiku/Sonnet work | M per 2 tutorials | no | docs checker limits (paragraph <= 700 chars) | ROADMAP, guide |
| Game / mine demo: tunnel digger built; mine demo (#2644, #2650, #2634) merged; water panel tomorrow; follow-ups: 3D excavator cuts, belt/spreader capacity, subsurface seam surfaces (approved 12-12); real terrain Geobasis NRW (dl-de/zero-2-0) derived procedurally, no data committed | doubles as WebAssembly measurement (AOT, single thread, bit equality with desktop) | L ongoing | no | `lignite-terrain` patch local only | memory, project files |
| Unity integration of the game | mentioned in ROADMAP idea | L | no | later | ROADMAP |
| Prior art for showcases: CGAL examples, libigl tutorials, geometry-central demos (all short single-feature); end-to-end pipelines are rarer, which is the differentiator | | | | | |

## 9. Close, drop or turn into docs (not done by me)

1. #2266: decision A+B merged in #2534.
2. #2609: close once the CheckInsideOut opt-in lands.
3. #2602: explained (hole caps on open inputs); docs line, then close.
4. #2230: probably done by #2448/#2461; one-line re-check, then close.
5. #2432: re-check after #2628; close or narrow.
6. #2454: re-check after #2628 (orientation by input).
7. #2642: closed by #2654 (accept thin slivers) once merged.
8. #2478: lever A merged (#2516); re-check the remainder, else close.
9. #1786 stabilisation phase and #1774 pilot ports: superseded by the corpus-run programme; confirm with Harmen (owner-only).
10. #929 net48 vs net10 (label `local`, last updated 11-29): ask whether still wanted.
11. #2153 umbrella: items 8-11 parked; keep only if a caller appears.
12. Parked plans (tet P4c, 2D research items, certified biharmonic, RDR 1b, DC coarse-first, brief 5) stay parked; not issues.
Also hygiene: `docs/ROADMAP.md` "Now" is dated 2026-12-08 and OPEN_TOPICS too (stale after about 150 merges); the daily docs freshness routine should refresh both.

## 10. Proposed order for the next budget week (2026-12-13 to 12-19)

Rule: in-flight first, then triage (cheap, high information), then re-measurements after merged fixes, then new builds. About 50 PRs/day is available, so budget (Opus reviews, runner hours) decides, not capacity.

1. **Sun 12-13:** mine demo water panel (Harmen's ask); merge #2628, #2654, CheckInsideOut opt-in; resume G4/G7 benchmarks after 22:51 reset (budget permitting).
2. **Mon-Tue:** triage #2655-#2659 (5 Sonnet sessions, rows exist, no runs); #2660 real-data run for remesh/contour/slice2d/Clipper2/CDT. Output: for each, "defect" or "oracle too strict", and new issues from #2660.
3. **Tue-Wed:** re-measure offsets after #2643, #2637, #2630, #2654 (MeshOffset and MiteredOffset Thingi runs); decide MESH_OFFSET_NARROW_BAND section 7 items; build the sparse grid (#2624).
4. **Wed-Thu:** boolean P1b/S2 results; #2409 B1 A/B decision; #2226 post-C1 re-measure; #2427 levers that pass the tier rule.
5. **Thu-Fri:** quad: second route after air-thickness diagnostic, defaults decision; refresh the four dated comparisons (alpha wrap/CGAL, tet/fTetWild, 2D mesher, UV atlas) in one runner batch.
6. **Throughout, low-cost filler for Haiku/Sonnet:** issue hygiene (section 9), #2651, #2653, #1928 slices, docs refresh, tutorial 1-2 (creation/queries, simplification), paper assessment note.
7. **Not this week:** showcases A/B (start after offsets and quad numbers are in; draft plan only), Brief 5, polycube, CGAL PMP repair run (needs owner OK for black box).

## 11. Owner decisions waiting (all owner-only)

1. ~~MESH_OFFSET_NARROW_BAND section 7, five choices~~ decided by Harmen 2026-12-12 17:53: all five as recommended (see section 12).
2. #2409/#2525 in-process A/B workflow; whether a gate for the 20 s rule on the fans is needed after the post-lever-4 measurement.
3. #2226 size exception vs adaptive window (after one run).
4. Defaults for RetryFinerScales and RetryAdaptedEdge (quad), and whether to build a second route.
5. Boolean strategy: speed redesign vs robustness as the product (audit rank 3).
6. Closing #1786, #1774, #929; Cao et al. patent check; CGAL PMP black-box run.
7. When to start the showcases and tutorials (the ROADMAP condition: "once current feature work is done").

## 12. Additions of 2026-12-12 evening (owner request: "write it on the plan, we do it tomorrow", for 2026-12-13)

### 12.1 Decided: MESH_OFFSET_NARROW_BAND section 7

Harmen approved all five choices as recommended (2026-12-12 17:53): (1) `MaxGridNodes` stays the limit on stored nodes; (2) statuses stay `GridTooLarge` (size) and `NotResolved` (undecidable); (3) `AllowCoarserCell` is a public field, default false, retry at d / 2; (4) the dense path is retired later, after the Thingi10K re-run; (5) a phase above 20 s becomes a defect issue once the sparse path exists (measure first). The sparse grid build (#2624) starts after the budget reset.

### 12.2 New research track 3: robust medial axis and skeleton pruning on noisy meshes

What: a literature thread (papers only, no code read) on how other disciplines prune the branches of a skeleton or medial axis under noise: persistent homology and the stability of the medial axis, neuron tracing (the TREES toolbox), vessel scale-space filters, Physarum and leaf venation flow models, river network pruning by drainage area, grassfire with curvature flow, Voronoi clearance in robotics.

Why: the same question appears in three open problems (the MiteredOffset cliff and its membranes, quad wall thickness and the air-thickness diagnostic, lattice detection). A rule that decides spurious from real branches would replace several local thresholds.

First hypothesis: judge a branch by the volume or flow it carries, not by its length (a long thin noise spike carries almost nothing; a short thick stub carries a lot). Method: write candidate rules down as predicates over local configurations, check them with Z3 on small cases, and turn each counterexample into a procedural fixture before any library code. Size: L (research), first step S (a survey note in `docs/research/`). Owner-only: no (a design decision when a rule goes into a library default). Dependency: none; feeds #2363, #2535 and the lattice work.

### 12.3 Side idea: Z3 search for frame-dependent exact ties

The #2628 case (a share of exactly 1/2 in exact arithmetic, decided by a float sum, so a rotated frame flips the result) is a class: a threshold compared with a quantity that can tie exactly on symmetric input. Idea: encode the thresholds of the repair and offset decisions (`share > 0.5`, vote fractions, `<=` against caps) and let Z3 look for small symmetric configurations where the compared quantity equals the threshold; each hit becomes a `Similarity.All()` fixture. Size: M. Owner-only: no. Prior art: the Z3 pilot of the project (`z3-pilot.yml`) for exact predicates; none known for decision thresholds.


### 12.4 New research track 4: fast intersection-free deformation and remeshing

What: a literature thread (papers only) on keeping a deforming or remeshed surface free of self-intersections without the cost of a global barrier solve. Baseline: incremental potential contact (IPC, Li et al. 2020), which is robust but slow. Cross-discipline ideas to read: cell vertex models with local contacts (tissue mechanics), molecular dynamics Verlet neighbour lists with a skin margin, conservative advancement from robotics, origami layer ordering, air meshes (Mueller et al. 2015), and crowd simulation with ORCA velocity obstacles.

Why: the shared lesson is to check locally, reuse neighbour lists across steps, and run the expensive exact check only when a safety margin is used up. With exact predicates the guarantee stays exact, not approximate. It ties to the remesher self-intersection guard (#2664) and to ARAP (#2655).

Method: survey note in `docs/research/`, then a spike on one case (a margin-based neighbour list in front of the exact intersection test) with a kill rule set before the spike. Size: L (research), first step S. Owner-only: no. Harmen approved adding the track on 2026-12-12 17:57.

### 12.5 New research track 5: robust cone placement and integer seams

What: a literature thread (papers only) on placing cone singularities and choosing integer seams for seamless, bijective parameterization. Baseline and prior art: QuadCover, mixed-integer quadrangulation (MIQ, Bommes et al. 2009), integer-grid maps, and the robust rounding work of Campen and Bommes. Cross-discipline ideas to read: topological defects of crystals on curved surfaces (scars) as self-placing, repelling cones; defect relaxation in liquid crystals (frame fields are nematics); interrupted projections in cartography; darts in tailoring; kirigami cut patterns; gridshell form-finding.

Why: it links the quad success target of 99 % (#2535) and the UV atlas overlaps (36 of 250 models). Both fail where cones sit badly or rounding breaks bijectivity.

First hypothesis: place the cones by a physics-like relaxation in the curvature field first, and round to integers afterwards. Method: survey note in `docs/research/`, then a spike on the failing quad and UV cases with a kill rule set before the spike. Size: L (research), first step S. Owner-only: no. Harmen approved adding the track on 2026-12-12 18:01.

### 12.6 Idea (not scheduled): turn-based tactics game on exact booleans

What: an original turn-based tactics game prototype on the library, where exact booleans change the level: cut, add and combine shapes, with elements such as freeze, flood and melt; exact volumes decide how much falls and how much water flows. Limits on freedom keep it a game: an action cost, destructible and indestructible materials, fixed verbs and shapes, and levels designed for several geometric solutions.

First prototype: one arena, 3 materials, 4 verbs, a few elements. Prior art: Into the Breach, Red Faction, Teardown, Noita. Size: L. Owner-only: no. Starts when Harmen decides (he approved noting the idea on 2026-12-12 18:14).

### 12.7 Cheaper remesher self-intersection guard (follow-up of #2664, for after the budget reset)

What: about 80 % of the extra cost of the safe preset is exact pair tests. Measure three structural levers: (1) a per-vertex safety margin (skip the exact test when the move is smaller than the distance to the nearest foreign triangle), (2) neighbour lists reused across passes, (3) one test per pass with local repair of the hits. Estimate: 3.4x slower today, perhaps 1.5 to 2x with the levers; unmeasured, so measure first (upper-bound check before any design).

Constraint: the output stays bit-identical to the current guard. Links to research track 4 (12.4). Size: M. Owner-only: no. Harmen approved adding it on 2026-12-12 18:16.

### 12.8 Mine demo follow-up after the water panel (from 2026-12-13)

What: a tet block model of the lignite seam with a procedural coal quality field (calorific value, ash, sulphur), interpolated from synthetic boreholes, and a "tonnes by quality" readout. It showcases the tet module and stays procedural (no real data committed).

Later ideas, not scheduled: extraction sequencing and stripping ratio, slope stability by FEM, groundwater flow feeding the water panel, subsidence and refilling. Size: M for the first step. Owner-only: no. Harmen approved adding it on 2026-12-12 18:51.

### 12.9 Mine demo stages after the tet block model

What, in order:
1. 3D groundwater: Darcy flow on tets with layered permeability, wells as sinks and a seepage face at the pit; steady state first, then transient. It drives the water panel.
2. 3D slope stability: limit equilibrium on 3D columns (an extension of the Bishop and Janbu methods, the Goldscheider/Gussmann approach, Hovland 3D); later FEM strength reduction on the tet mesh.
3. Coupling through pore pressure, so that pumping visibly raises the safety factor.

First step: a literature thread that confirms what the mining authority in NRW requires for a slope stability proof (methods, safety factors, water load cases). Demo output is labelled as not certified. Prior art: MODFLOW, FEFLOW. Size: L overall, first step S. Owner-only: no. Harmen approved adding it on 2026-12-12 19:55.
