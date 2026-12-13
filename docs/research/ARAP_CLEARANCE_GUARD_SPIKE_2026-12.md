# Spike: vertex clearance bound as an intersection guard for ARAP drags (2026-12-13)

Follow-up of [INTERSECTION_FREE_DEFORMATION_2026-12.md](INTERSECTION_FREE_DEFORMATION_2026-12.md) section 6. Probe: [benchmarks/ArapClearanceGuardProbe](../../benchmarks/ArapClearanceGuardProbe/README.md)
(master c0e52b0 plus the probe; no library change, no default changed). 4 cores, net10.0 Release, serial, one machine, minimum of 3 repetitions.

## Result in short

- **Not killed, and not yet a feature.** On the main case (a bar bent by far handles next to a static bar, 2356 vertices) the guard saves 51 % at 240 frames and 76 % at 480 frames, and loses 9 % at 120 frames. The saving depends on how many frames a drag has, not on the mesh.
- **Why:** the number of bound refreshes is set by the path length divided by the bound (63 to 71 refreshes at every frame count), while the baseline pays one sweep per frame (about 19 ms). The guard wins once a refresh (about 30 ms here) is spread over about two or more frames.
- **The known-gain case behaves as predicted** (1 refresh, 60 and 240 certified frames, 88 % and 97 % saving), so the probe measures the lever.
- **Soundness:** 0 failures in 89 800 random and 449 adversarial bounded moves against the exact pairwise oracle; the mutant gamma = 0.55 fails 216 of 449 adversarial moves.
- **Negative control** (two bars 0.02 apart, one slides past the other): the guard loses 193 %. The bound is gamma times the gap (0.009) and a frame moves 0.01, so no frame is certified. This is the stall that half-space bounds (idea 3 of the note) would remove.

## Kill rule and probe validation

The kill rule of the note: stopped if the guard saves less than 30 % on the plate and sphere cases. Verdict: **not stopped, cause understood.** The sphere case was not run (one more procedural case is needed before a feature decision). Validation of the probe:

1. *Matches master.* The ARAP path is master's solver, unchanged. The baseline is `MeshSweepCollision` itself. Every guard run stops at the same frame as the baseline, and every certified frame also gives `NoCollision` in an outside-the-timing sweep (0 disagreements in all runs). The final state passes `MeshRepairMetrics.HasSelfIntersections`.
2. *A profile explains the time.* Baseline sweep, far_bars with 240 frames (4171 ms): tree preparation 1179 ms, candidate collection 2291 ms, the rest of the pair work 683 ms. So 83 % of a sweep is broad phase, which the guard replaces. Guard (2039 ms): bounds 1967 ms (edge-edge distances 1322, vertex-triangle 291), frame checks 4 ms, three fallback sweeps 68 ms.
3. *A procedural case with a known gain.* `far_small` bends bar 1 by 1 degree: the total motion (0.012) is below the smallest bound (0.03), so exactly one refresh is predicted. The probe shows one.

## Table (hops = 0, the scope of the self sweep; gamma = 0.45)

| case | frames | search radius (mean edges) | baseline ms | guard ms | saving | refreshes | certified frames |
|---|---:|---:|---:|---:|---:|---:|---:|
| far_small | 60 | 4 | 1242 | 148 | 88 % | 1 | 60 of 60 |
| far_small | 240 | 4 | 4613 | 149 | 97 % | 1 | 240 of 240 |
| far_bars | 120 | 1 | 2002 | 2191 | -9 % | 71 | 104 of 106 |
| far_bars | 240 | 1 | 4171 | 2039 | 51 % | 65 | 211 of 213 |
| far_bars | 240 | 1.5 | 4063 | 2584 | 36 % | 65 | 211 of 213 |
| far_bars | 480 | 1 | 8044 | 1949 | 76 % | 63 | 424 of 427 |
| far_bars_coarse (212 vertices) | 60 | 1.5 | 152 | 192 | -26 % | 40 | 27 of 45 |
| slide_gap (negative control) | 100 | 1 | 1986 | 5823 | -193 % | 100 | 0 of 100 |

## What this says

- **The bound is set by the mesh's own resolution, not by the distance to other sheets.** With only shared vertices excluded, each vertex's smallest stencil is a near neighbour (the opposite vertex of an adjacent triangle, about 0.07 here), so b is about 0.03 on a mesh with 0.09 edges, whatever the distance to the second bar. Excluding the 1 to 3 ring (hops) would raise it but leaves the near field unguarded between frames; that variant was not measured.
- **The bound computation is unoptimized** (a dictionary grid, hash-set ring tests, edge-edge pairs are 67 % of its time). A hierarchy with pruning by the current minimum should cut it several times, which moves the break-even frame count down. Not tried.
- **A guard of this kind pays for dense drags** (interactive frames, small steps) and loses for coarse jumps and for sliding contact.

## Options for the owner

- **A. Stop here.** Keep the note and the probe; no feature.
- **B. One more step (recommended):** an optimized bound computation (hierarchy, pruning by the current minimum) and the sphere case, then decide on a feature `ArapMeshDeformer` option "guard path". Risk: the gain exists only for dense paths.
- **C. Half-space bounds** (idea 3) to remove the sliding stall, after B.
