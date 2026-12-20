# Speed of the exact boolean's rounding phase (P7): design note

Status: step 1 of the rounding speed package (issue #2751, goal of 2026-12-20: both-clean booleans within about 2x of Manifold,
today a median of 3.66x). No library code in this step. Every number is quoted from a run or a local probe named next to it.
Marks: `[run]` measured on a GitHub runner, `[local]` measured in the cloud container on procedural cases (4 cores, noisy),
`[read]` read in the code at master 19e2f52, `[inferred]` the author's reading.

## 1. Where the rounding time goes

Data: run 50647680777 (`boolean-scaling.yml`, probe `claude/rounding-steps-probe` at 182f8896, step timers inside
`MeshRoundingRepair.Apply`; 40 normal Thingi10K pairs x union/difference = 80 rows, 3 repeats, 1 and 4 threads; canary green,
hashes equal on all rows). The rounding phase is 4628 ms of 14942 ms at 1 thread (31 %) and 3650 of 10071 ms at 4 threads
(36 %). Sum over the 80 rows of the per-row median, 4 threads:

| step of `Apply` | ms | share of rounding | share of the boolean |
|---|---:|---:|---:|
| first pair search (`first_pairs`) | 1230 | 33.7 % | 12.2 % |
| outside the timed steps (constructor, `KeepWhenEmptied` scan of the inputs, box and volume before and after) | 433 | 11.9 % | 4.3 % |
| setup (`setup_init`: anchors, boundary edges, hubs, flags) | 400 | 11.0 % | 4.0 % |
| `component_scales` | 293 | 8.0 % | 2.9 % |
| finite and range scans | 288 | 7.9 % | 2.9 % |
| tree of all triangles for the first search (`tree`) | 284 | 7.8 % | 2.8 % |
| repair passes (`repairs`) | 229 | 6.3 % | 2.3 % |
| degenerate scan | 180 | 4.9 % | 1.8 % |
| position map of all vertices | 106 | 2.9 % | 1.1 % |
| rest (exact flags, tiny components, late tree, contacts) | 207 | 5.7 % | 2.1 % |

Findings:

- [run] **On both-clean operations the rounding is certification, not repair.** All 80 rows start with 0 intersecting pairs;
  edits (degenerate slivers only) occur on 19 rows; the repair passes are 6 % of the rounding. So a parallel or smarter
  repair (snap rounding, conflict-graph colouring of edits) cannot move the median; the cost is in proving that the
  rounded mesh has no defect.
- [run] **The first pair search falls back to the full search on 42 of 80 rows**, and those rows hold 1150 of the 1230 ms of
  `first_pairs` and all 284 ms of `tree`: about 39 % of the rounding, 14 % of the boolean at 4 threads (14 % also at 1 thread:
  1700 + 335 of 14942 ms). [read] The cause is the cap of the local first search of #2621: it runs only while the non-exact
  triangles (those with a constructed corner) are at most 1/16 of the result (`LocalScanMinRatio`). The PR chose the cap
  without a calibration ("where the non-exact share is above a sixteenth, nothing changes").
- [run] The linear scans over all triangles and vertices (setup, component scales, finite and range scans, degenerate scan,
  positions, exact flags, the input scan before `Apply`) are 1764 ms, 17.5 % of the boolean at 4 threads. Several are serial
  (`component_scales` uses a serial component search, the position map is a `Dictionary` with one `List` per vertex, the
  boundary and hub scans walk every vertex), the parallel ones run ten passes of their own over the same triangles.
- [run] Parallelism alone: by the coordinator's bound (#2751 comment 7890316715) the parallel-only gain of the normal class is
  about 21 %, inside the run noise; the size class already scales 2.5x. So the levers below are serial cost reductions first.

## 2. Why the rounding serialises

- [read] Serial structures: `MeshRepairMetrics.ComponentBoxes` (one search over the vertex graph), `atPosition`
  (a hash map filled vertex by vertex), `BoundaryEdgeIndices`, `hub_vertices`, and the `IsThinOrTiny` scan of both inputs in
  `ExactMeshBoolean` (`connected_components` per input). Together they are the `s` of 0.72 the scaling run gives the phase.
- [read] The full first search is parallel per query, but it first builds a box tree of all triangles; small results do not
  amortise the parallel loops (#2751: setup and input phases scale 1.2x).
- [inferred] Memory traffic: each scan reads the three corners of every triangle again (about 72 bytes per triangle per
  pass); ten passes on a 50k-triangle result read about 36 MB, which is the order of the measured times.

## 3. Prior art

- Manifold (floating-point booleans with symbolic perturbation, github.com/elalish/manifold) guarantees a manifold
  output but does not certify that the rounded output is free of self-intersections, so it has no certification pass;
  [Cherchi, Pellacini, Attene, Livesu 2022](https://arxiv.org/abs/2205.14151) keep the output in implicit (indirect) points;
  [Lévy 2024](https://arxiv.org/abs/2405.12949) computes exact constructions and rounds them without a repair. Our P7 is the
  price of the "clean doubles" guarantee; the lever is to make its proof output-sensitive, not to drop it.
- Output-sensitive certification: the #2431 lemma (two triangles whose corners are all exact input points do not intersect,
  since the exact result does not self-intersect and the doubles are the exact points) is the same coherence argument as
  incremental collision detection (Cohen, Lin, Manocha, Ponamgi, I-COLLIDE, 1995: only moved objects are re-tested).
- Snap rounding (Hobby 1999; Halperin and Packer 2002; Devillers, Lazard, Lenhart 2018 for 3D) and parallel mesh edits by
  independent sets (Freitag, Jones, Plassmann 1999) or deterministic reservations (Blelloch, Fineman, Gibbons, Shun 2012)
  address the repair; by section 1 the repair is not the cost on both-clean inputs, so they are not pursued here.
- Pass fusion over flat arrays (structure of arrays) is the standard remedy for memory-bound linear passes; the library already
  does it in the classification (`ExactMeshBoolean` patches) and in #2632 (setup scans in parallel blocks).

## 4. Levers, with bounds

Bounds are shares of the boolean at 4 threads on the normal class (run 50647680777); "realistic" is the author's estimate.

| lever | what | output | bound | realistic |
|---|---|---|---:|---:|
| R1 | first search always local (no 1/16 cap), with the full search's separating axes; full search kept only where a non-exact triangle has a hub corner | bit-identical (same sorted pair list, #2431 lemma) | 14 % | 8-10 % |
| R2 | one fused, block-parallel pass for bounds, volume, anchors, finite and range check, exact flags, degenerate area test; `VolumeAfter` = `VolumeBefore` when the mesh timestamp did not change | bit-identical (same functions, same summation blocks) | 9 % | 5-6 % |
| R3 | serial structures made parallel or lazy: component boxes by a block union-find, the position map as a sorted array (map only where an edit needs it), boundary and hub scans fused into R2 | bit-identical | 6 % | 3-4 % |
| A1 | assembly simplify (6.8 % at 4 threads, s 0.87) | to be studied | 6 % | open |

[local] R1 on procedural sphere pairs (uv spheres, rotated shifted copy, hashes equal in every run): the first search plus its
tree went from 10.4 to 2.6 ms (3.5k triangles, 1T), 26.8 to 8.7 ms (13k, 1T) and 40 to 10 ms (41k difference, 4T). On a
result with a non-exact share of 44 % (sph12) local still beat full.

**Total**: R1 to R3 together about 16-20 % of the boolean at 4 threads (rounding about -50 %). This does not reach 2x alone:
with the rounding at zero the normal median would be about 3.66 x 0.64 = 2.3x. The rest needs the pair search of the
intersections (25 % at 4 threads, owned by the measurement thread) and assembly. [inferred]

## 5. R1 in detail (the first lever)

- [read] Today: `localNonExactTids` is collected only while `total <= (TriangleCount - 1) / 16`; otherwise `rebuild_tree` and
  `intersecting_pairs_all` (tree of all triangles; queries by the non-exact triangles; separating axes; hub-star and outlier
  partition paths). The local path builds a tree of the non-exact triangles and queries it with every triangle whose box
  meets their union; it has no separating axes and no hub-star path.
- Change: (1) no ratio cap; (2) the local search uses the separating axes of the non-exact triangles (`TriangleSeparatingAxes`,
  the lemma of SNAP_ROUNDING_3D.md 5.3), one-sided (the query triangle's axes are not computed); (3) fallback to the full
  search when a non-exact triangle has a corner that is a hub at the start (`hubAtStart`), because the local path has no
  hub-star decomposition (#2230) and a fan of d non-exact triangles around a hub would cost d^2 pair tests.
- Why the output is identical: both searches return the sorted list of all intersecting pairs that are not exact-exact; the
  filters are conservative (axes: a pair apart along an axis has no common point). The rest of `Apply` reads only that list
  and builds the full tree lazily where a defect needs it (`tree_late`), as on the local path today. `CheckOnThisThread`
  already compares the local list with a full search of every pair.
- Counters that change (not output): `UsedLocalNonExactScan`, `SkippedExactQueries`, `AxisApartPairs`; the first search charges no
  effort (#2621), so budgets are unchanged.
- Risk: a result with a very large non-exact share and long thin triangles, where the full search's outlier partition (#2359)
  is faster than a tree query per triangle. Addressed by the A/B rule below (no row slower with non-overlapping ranges);
  open until measured.

## 6. Verification plan (R1; R2 and R3 follow the same plan)

- Tests: local equals full under `CheckOnThisThread` on a case above the old cap (union, difference, intersection); a hub case
  takes the full search; reuse of one instance; serial equals parallel; `Similarity.All()` frames, 2^k scales bit for bit; the
  existing `RoundingLocalFirstSearchTests` keep passing; a case with initial intersections above the old cap.
- Hand mutants for the exact review: cap kept; hub fallback inverted; axes test with the arguments swapped (query axes that
  were never computed); `ta > tid` order; non-exact list not joined in block order.
- Real data: in-process `benchmark-ab` (switch on the old cap), pre-registered on #2751 with kill formula, canary and
  known-gain case before the dispatch.

## 7. Weak points

- The step timers sum to 88 % of the rounding phase; the 12 % outside them is attributed by reading the code, not by a timer
  [open; R2's probe splits it].
- Normal class only for the step data; the size class leg of run 50647680777 is not read here [open].
- Local timings in the container vary by up to 30 % between runs; only the runner A/B decides [accepted].
- R1's bound assumes the local search on the 42 fallback rows costs about a third of the full search, from procedural spheres,
  not from those rows [open; the A/B measures it].
