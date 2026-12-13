# Spike: vertex clearance bound as an intersection guard for ARAP drags (2026-12-13)

Follow-up of [INTERSECTION_FREE_DEFORMATION_2026-12.md](INTERSECTION_FREE_DEFORMATION_2026-12.md) section 6. Probe: [benchmarks/ArapClearanceGuardProbe](../../benchmarks/ArapClearanceGuardProbe/README.md)
(master c0e52b0 plus the probe; no library change, no default changed). 4 cores, net10.0 Release, serial, one machine, minimum of 3 repetitions.
Two rounds: round 1 (one scene, unoptimized bound) and round 2 (option B: optimized bound, three scenes, pre-registered criterion, [#2708](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2708)).

## Result in short

- **Pre-registered verdict: Stop.** Criterion (written before measuring): at the density "median over frames of the largest vertex displacement is at most 0.5 mean edge", at least 30 % saving on all three scenes, else stop. All three scenes lose at that density: bent bar -98 %, dented sphere -136 %, irregular torus -126 %.
- **Cause understood.** A frame is certified only if every vertex stays within its bound of the reference, and the bound is set by the mesh's own near field, not by other sheets. On the regular meshes it is about 0.27 mean edge (bar) and 0.26 (sphere); on the irregular torus it is 0.026 at the minimum and 0.14 at the median, because sliver neighbours give tiny vertex-triangle distances. A refresh costs about as much as one sweep (19 ms against 11 to 19 ms), so the guard needs several frames per refresh.
- **Where it does pay:** very dense paths on a regular mesh. The bar saves 44 to 47 % at 0.1 mean edge per frame and 70 % at 240 frames (about 0.2 edge); the sphere saves 4 % at 0.1 and loses at 0.25; the torus never certifies a frame at hops = 0.
- **Sound throughout:** 0 of 89 800 random and 0 of 449 adversarial bounded moves intersect against the exact oracle; the mutant gamma = 0.55 fails 216 of 449. In every run the guard stops at the baseline's frame, no certified frame disagrees with the sweep, and the final state passes `MeshRepairMetrics.HasSelfIntersections`.
- **Recommendation:** stop the opt-in guard on this lemma at hops = 0. One lever is left and is not measured to the end (section 5).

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
- **Thingi10K real data** was not used: the rule allows it on GitHub runners only, and a new workflow is owner-only.
