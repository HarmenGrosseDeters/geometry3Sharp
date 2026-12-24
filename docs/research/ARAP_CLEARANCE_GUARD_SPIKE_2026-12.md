# Spike: vertex clearance bound as an intersection guard for ARAP drags (2026-12-13)

**Status: stopped, cause understood** (owner decision 2026-12-13, option A). Reopen if (a) a true drag API for ARAP exists (many small frames), or (b) the use case is clean, sliver-free meshes, where the bound is large (two real models saved 54 and 58 %). The 2-ring variant (option B below) was not measured on real data and stays a reopen path.

Follow-up of section 6 of the literature study `INTERSECTION_FREE_DEFORMATION_2026-12` (removed, last at commit `f30fc4b172`). Probe: [benchmarks/ArapClearanceGuardProbe](../../benchmarks/ArapClearanceGuardProbe/README.md)
(master c0e52b0 plus the probe; no library change, no default changed). 4 cores, net10.0 Release, serial, one machine, minimum of 3 repetitions.
Two rounds: round 1 (one scene, unoptimized bound) and round 2 (option B: optimized bound, three scenes, pre-registered criterion, [#2708](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2708)).

## Result in short

- **Pre-registered verdict: Stop.** Criterion (written before measuring): at the density "median over frames of the largest vertex displacement is at most 0.5 mean edge", at least 30 % saving on all three scenes, else stop. All three scenes lose at that density: bent bar -98 %, dented sphere -136 %, irregular torus -126 %.
- **Cause understood.** A frame is certified only if every vertex stays within its bound of the reference, and the bound is set by the mesh's own near field, not by other sheets. On the regular meshes it is about 0.27 mean edge (bar) and 0.26 (sphere); on the irregular torus it is 0.026 at the minimum and 0.14 at the median, because sliver neighbours give tiny vertex-triangle distances. A refresh costs about as much as one sweep (19 ms against 11 to 19 ms), so the guard needs several frames per refresh.
- **Where it does pay:** very dense paths on a regular mesh. The bar saves 44 to 47 % at 0.1 mean edge per frame and 70 % at 240 frames (about 0.2 edge); the sphere saves 4 % at 0.1 and loses at 0.25; the torus never certifies a frame at hops = 0.
- **Sound throughout:** 0 of 89 800 random and 0 of 449 adversarial bounded moves intersect against the exact oracle; the mutant gamma = 0.55 fails 216 of 449. In every run the guard stops at the baseline's frame, no certified frame disagrees with the sweep, and the final state passes `MeshRepairMetrics.HasSelfIntersections`.
- **Recommendation:** stop the opt-in guard on this lemma at hops = 0: the real-data run (Thingi10K, below) gives a median -135 %. One lever is left and is not measured on real data (options).

## Optimization of the bound (round 2)

Every vertex-triangle and edge-edge pair is skipped if the boxes of its two primitives lie farther apart than the largest current bound of its vertices (it cannot lower any of them), and the shared-vertex test needs no hash set. The distance evaluations per refresh fall about 100 times (2.9 M to 16 k edge-edge pairs on the known-gain case). One refresh on the bar costs 19 ms (was about 120 ms); 60 % of it is now grid traversal, not distances. Bar with 240 frames: saving 51 % -> 70 %; 120 frames: -9 % -> 34 %.

## Table: three scenes, three densities (hops = 0, gamma = 0.45, search radius 1 mean edge)

Density is the median over frames of the largest vertex displacement of the frame, in mean edge lengths. Baseline = `MeshSweepCollision` (serial) per frame, guard = bound check with a sweep as fallback.

| scene (vertices) | density | frames | baseline ms | guard ms | saving | refreshes | certified |
|---|---:|---:|---:|---:|---:|---:|---:|
| bent bar next to a static bar (2356) | 0.42 | 32 | 591 | 1168 | -98 % | 29 | 0 of 28 |
| bent bar | 0.20 | 64 | 1267 | 1436 | -13 % | 58 | 41 of 57 |
| bent bar | 0.09 | 134 | 2535 | 1425 | 44 % | 74 | 117 of 119 |
| dented sphere, no contact reached on the path (1736) | 0.27 | 64 | 711 | 1679 | -136 % | 64 | 0 of 64 |
| dented sphere | 0.14 | 128 | 1412 | 1948 | -38 % | 128 | 124 of 128 |
| dented sphere | 0.10 | 176 | 2064 | 1987 | 4 % | 130 | 173 of 176 |
| irregular torus (1800) | 0.44 | 32 | 410 | 926 | -126 % | 32 | 0 of 32 |
| irregular torus | 0.22 | 64 | 841 | 1979 | -135 % | 64 | 0 of 64 |
| irregular torus | 0.10 | 140 | 1926 | 4367 | -127 % | 140 | 0 of 140 |
| known gain: bar bent 1 degree (2356) | 0.002 | 60 | 1324 | 84 | 94 % | 1 | 60 of 60 |
| negative control: bars 0.02 apart, one slides (2356) | 0.10 | 100 | 1986 | 5823 | -193 % | 100 | 0 of 100 |

Baseline sweep profile (bar, 240 frames, 4171 ms): tree preparation 1158 ms, candidate collection 2288 ms, the rest of the pair work 697 ms: 83 % broad phase, which the guard replaces. Initial bound over the mean edge: bar 0.27 (every vertex), sphere 0.19 to 0.30, torus min 0.026, 1 % 0.046, 10 % 0.093, median 0.14.

## Real data (Thingi10K, 2026-12-13, run 49090382666, library commit d41f291f)

Pre-registered on #2708: the guard is worth an opt-in if the median saving on real models is at least 30 % at 0.1 mean edge per frame. The probe runs inside the ARAP module's bend case of `RealDataModulesThingi` on clean Thingi10K models of at most 20 000 triangles (160 models ran; the largest has 9204 vertices). The repo has no ARAP drag: the module (and `DeformDemo`) do one jump of 0.1 of the diagonal, which is a median 2.75 mean edges (10 % of models 1.2 or less, 90 % 6.8 or more) and is one frame, where the guard cannot beat one sweep.

| density (edges per frame) | models measured | skipped (deadline) | median saving | models with saving of 30 % or more | median certified share |
|---|---:|---:|---:|---:|---:|
| 0.5 (median reached 0.43) | 159 | 1 | -45 % | 12 | 0 % (zero in 159 of 159) |
| 0.1 (median reached 0.07) | 134 | 26 | -135 % | 2 | 0 % (zero in 129 of 134) |

- **Verdict: Stop** by the registered rule (median -135 % at 0.1, threshold +30 %). Models that ran at least half of their frames give -77 % (0.5) and -153 % (0.1).
- **Soundness on real data:** all 159 and 134 measured models have the same stop frame as the baseline, 0 disagreeing certified frames and a clean final state.
- **Cause, from the bound statistics:** the median clearance is 0.047 mean edges at the start (the smallest of each model: median 0.0005, overall 2e-9) and 43 % of the triangles are slivers (smallest altitude below 0.1 mean edge); 122 of 159 models have more than 10 %. A vertex whose bound is a small fraction of the step can never be certified, so the guard pays a refresh on every frame.
- **Known gain on real data:** the only two models that certify (87430 and 87431, about 600 vertices, a regular mesh with clearance median 0.51 and no slivers) save 58 % and 54 %, as the procedural known-gain case predicts.
- **Coverage:** 25 of the dense runs hit the 200 s deadline in the ARAP solves (larger models), so the dense result is for smaller models. The baseline sweep stops before the last frame in 98 of 134 models (the sweep reports a possible contact within the 0.1 diagonal jump; it is conservative); the guard stops at the same frame.

## Probe validation

1. *Matches master.* The ARAP path is master's solver, unchanged; the baseline is `MeshSweepCollision` itself; every guard run stops at the baseline's frame; 0 certified frames disagree with an outside-the-timing sweep; final states are clean.
2. *A profile explains the time.* The sweep split above, and per guard run the split into vertex-triangle, edge-edge, check and fallback-sweep time (checks are 3 ms; fallback sweeps are the 3 to 4 frames near contact).
3. *A procedural case with a known gain.* One predicted refresh, one measured (94 %).

## The near-field effect, measured (hops variants, not equivalent in scope)

Excluding pairs within 1 or 2 edges of the stencil from the bound (they would then need a local exact check, not built) raises the bound: irregular torus at 0.22 density, hops = 0: 0 of 64 certified, -124 %; hops = 1: 55 of 64, -95 %; hops = 2: 64 of 64, +11 %, bound 0.45 mean edge for every vertex (the cap). At hops = 2 only 12 k vertex-triangle pairs are evaluated, yet a refresh still takes 20 ms: grid traversal dominates.

## What this says and the options

- **The lemma is sound but its bound is a property of the mesh, not of the scene.** On an irregular or fine mesh the near field leaves no room. This is why the guard does not beat a sweep at realistic densities with hops = 0.
- **A) Stop (recommended, by the pre-registered rule).** Keep note and probe; no feature. The result is a clean negative with a known cause.
- **B) One step more, not measured:** hops = 2 with a local exact patch check per frame, and a traversal that costs a few ms (the pairs to evaluate are about 12 k). The upper bound is bounds time 20 ms -> a few ms per refresh, i.e. a saving of 60 % or more on the torus if the patch check is cheap. It changes the guarantee (the near field is checked by the patch test, not by the lemma), so it needs its own design and exact review. Costs about two days.
- **C) Half-space bounds** (idea 3) remove the sliding stall, but do not touch the near-field limit; only worth it after B.
- **Real data (section above) confirms the stop.** The hops = 2 variant was not measured on real data; with 43 % slivers the 2-ring near field is likely to hold slivers too.

## Follow-up measurements (2026-12-13)

- **hops = 2 is closed.** Run 49096157253 (29 sliver-rich models): median saving -171 % at 0.1 and -138 % at 0.02 edge/frame (breaker: -40 % and -51 %). The variant is also unsound: run 49101638898 shows a certified frame that the sweep flags in every model with a different stop frame, because the 2-ring near field is unguarded. The first disagreement counter missed this (off by one, fixed on the hops2 branch).
- **How often ARAP on master introduces self-intersections** (run 49095513447, all 2942 clean Thingi10K inputs up to 60000 triangles, canary ok in every row): 55.8 % of 13756 (model, motion) pairs [54.9, 56.6], 2754 of 2942 models in at least one motion. By motion: module bend 72 %, bend 0.45 31 %, bend 1.0 60 %, twist 82 %, stretch 32 %. Solves that end in MaxIterations: 62 %, in Success: 18 %. The exact check costs a median 2.2 % of the solve (p90 7.8 %).
