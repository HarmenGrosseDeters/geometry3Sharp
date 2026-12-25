# Remesh2Reference

Step 0 of Remesh 2.0 ([#2229](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2229), measurement only, no library change): `Reducer` and `Remesher`
against two reference tools, **judged by one oracle**.

| Reference | Role | Licence | Call |
|---|---|---|---|
| [meshoptimizer](https://github.com/zeux/meshoptimizer) (release tag pinned in the workflow) | simplification (`meshopt_simplify`, `meshopt_simplifySloppy`) | MIT | `meshopt/meshopt_driver.cpp`, public API only |
| [pmp-library](https://github.com/pmp-library/pmp-library) (release tag pinned in the workflow) | isotropic remeshing (`uniform_remeshing`), decimation (`decimate`) | MIT | `pmp/pmp_driver.cpp`, public API only |

Both are black boxes: built on a GitHub-hosted runner from their releases by the workflow `remesh2-reference`; their source is not copied or
ported into this repository and is not read for its algorithms. Thingi10K meshes (the 20 of `RemeshBenchmark/fetch_data.py`) are fetched at run time
and never committed; only metrics are published.

## What is measured

Per mesh, one process at a time (time is a result):

- **reduce** to 10 % and 1 % of the input's triangles: ours `default` and `si` (`PreventSelfIntersections`, up to 60,000 triangles), meshoptimizer `simplify`
  and `sloppy` (error limit 1, so the triangle count is the target), PMP `decimate` to the same share of the vertices;
- **remesh** to 1 x and 2 x the mean edge length of the input: ours `default` and `safe` (`ApplySafePreset()`), the settings of `g3cli remesh` (20 passes,
  smoothing 0.5, projection onto the input, boundary loops and 30 degree creases kept), PMP `uniform_remeshing` (10 iterations, projection on, no feature
  preservation: a difference of the settings, not of the oracle).

Matched modes (second run): meshoptimizer `simplify_error` (no count target; the error limit is the larger of the two certified Hausdorff bounds of our
default result at that share, times the box diagonal, divided by `meshopt_simplifyScale`), so the table compares triangle counts at about the same
distance; PMP `uniform_matched` (the edge length that gives the input's triangle count at 1 x and the triangle count of our default result at 2 x, from
the surface area, equilateral triangles).

Every output is evaluated by `Remesh2Reference.dll evaluate` against the input: triangles (and relative to the target), `MeshRobustRepair.NotCleanReasons`
(clean), self-intersecting pairs (input / output), minimum angle and p01, triangles below 0.5 or above 170 degrees, certified one-sided Hausdorff upper
bounds both ways (`MeshHausdorffDistance`, tolerance 0.001 of the box diagonal), F-scores at 0.1 % and 0.5 %, genus. Times: ours in process (median of
two runs after a warm-up run; one run for `si` and `safe`; tiered JIT off, because every call is a fresh process: with it the same operation was 2 to 5 x slower than in the baseline benchmark, which runs 100 cases in one process), the references the call alone (no I/O).

Notes: meshoptimizer takes `float` positions (the input is rounded to `float` for it, an advantage and a source of error that is its own); PMP needs a
manifold triangle mesh (the 20 meshes are closed and manifold). The `si` and `safe` variants are not a fair speed comparison with tools that do not check
self-intersections; the columns say which tool does.

## Usage (on a runner; the references are not built locally)

```
python3 benchmarks/RemeshBenchmark/fetch_data.py
dotnet build benchmarks/Remesh2Reference -c Release
python3 benchmarks/Remesh2Reference/compare.py --dll benchmarks/Remesh2Reference/bin/Release/net10.0/Remesh2Reference.dll \
  [--meshopt <meshopt_driver>] [--pmp <pmp_driver>] --selection benchmarks/RemeshBenchmark/data/selection.csv \
  --meshes benchmarks/RemeshBenchmark/data/meshes --work <dir> --out results [--only <regex>]
```

Without `--meshopt` / `--pmp` only our rows are produced (the oracle alone works anywhere). The workflow `.github/workflows/remesh2-reference.yml`
(manual dispatch) also runs the fresh baseline of `benchmarks/ReducerRemesherBaseline` on the same meshes (job `baseline`). Results: the artifacts
`remesh2-reference-results` (`reference.jsonl`, `analysis.md`) and `remesh2-baseline-results`, and the issue.

## Step 1a: where the slivers appear (`attribute`, `attribute.py`, job `attribution`)

`Remesh2Reference.dll attribute in.obj <variant> <factor>` runs the Remesher of `ours remesh` (20 passes) with a counting subclass (the profiling hooks and
`ProcessEdge`; the Remesher is not changed) and prints per pass the triangles below 5 degrees after the edge operations, after the smoothing and after the
projection, and the numbers of splits, collapses and flips. `attribute.py` runs 17 variants (the existing switches: `flips_off`, `collapses_off`,
`splits_off`, `smooth_off`, `project_off`, `cotan`, `meanvalue`, `q0.2` / `q0.3` / `q0.4` (`MinTriangleQuality`), `smooth0.25`, `smooth1`, `safe`, `si`, and
combinations joined by `+`) over the meshes at 1 x and 2 x the mean edge and writes `attribution.md`: per variant the medians of p01, triangles below 0.5 and
5 degrees, time, the clean share, and the triangles below 5 degrees created and removed by each phase. Dispatch: `remesh2-reference.yml` with `jobs=attribution`
(the job prints the table into its log). Unit test of the aggregation: `python3 -m unittest test_attribute` in this directory.

`attribute.py --inv` (the workflow passes it) also times the 20 passes with `RejectInvertingPasses` on and off (`timeit`, no counters, minimum of 3 runs for the
default path, 1 for the safe path) and reports the share of the guard in the time: the study parked in
[INVERSION_GUARD_SNAPSHOT.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/INVERSION_GUARD_SNAPSHOT.md), measured on the safe preset.

## Step 1b: the post-pass after the safe preset, and the split of the collapse refusal (`attribute`, `ours`, `compare.py`)

- Variants `safe+qp` and `safe+qp_free` (`attribute.py` `VARIANTS`, `compare.py` remesh variants): after the 20 passes `RemeshQualityPass` runs on the result with the
  Remesher's `MeshConstraints`, the input as reference and a band of 0.5 % of the input's box diagonal (the band of `benchmarks/RemeshQualityBenchmark`; the safe
  preset has no band of its own). `qp`: the pass's defaults; `qp_free`: `PinCreaseCorners = false`, `MergeCreases = true`. `compare.py` gives the Hausdorff
  bounds, the self-intersecting pairs, clean and the total time (passes plus pass) next to `safe`; `attribute.py` gives p01, below 0.5 / 5 degrees, clean, the pass time
  and its operation counts (the survivor analysis is skipped for them: the constraints' edge ids refer to the mesh before the pass).
- `BlockerOf` splits `vertex_constraints` of step 1a into `vertex_both_pinned` (two pinned vertices), `vertex_pinned_target` (one pinned, the other on a
  different curve), `vertex_curves_differ` (both on curves, not the same curve with the edge on it) and `lost_side_edge` (`can_collapse_vtx` passes, but the
  collapse would lose a constrained edge of a side triangle). Same order and conditions as `can_collapse_constraints`. Counters only, no library change. The replay
  of the other guards is as in step 1a (flat, flip, turn and fold only with `PreventNormalFlips` or `MinTriangleQuality`; the intersection test and
  `MaxDeviation` are not replayed: they are in "other").
- `s_acute` / `s_acute_due`: survivors with a corner below 5 degrees inside a sector of less than 5 degrees between two constrained or boundary edges at one vertex (the
  sum of the fan's corners), and of them those with a collapse due. Unavoidable without relaxing the constraints.

Step 1b, the second round (the coordinator's go, 2026-12-06): `pin_ends` (attribute) counts, for each survivor whose short edge is refused by the vertex constraints, the kinds of the two ends
(bowtie, curve_end, junction, no_curve, corner_real, corner_noise for a pinned end; slide, slide+same, free otherwise; `attribute.md` section "Kinds of the pins that block the due collapses").
Variant part `trace` (run for the mesh 1053376 at 2 x, `TRACE_MESHES` in `attribute.py`): logs the first triangles below the area limit of
`MeshRobustRepair.NotCleanReason` (1e-12 x diagonal^2) with the operation that made them, the pass, and the constraint state of the vertices.

Outcome of step 1b (#2229; runs 47706137393, 47706263535, 47719131449): the post-pass after the safe preset (`safe+qp`) reaches p01 6.8 / 2.45 and does not meet the acceptance; a
tried repair that judged the pinned curve corners at the target edge length (not merged: it changed nothing on 17 of 20 meshes) showed that the blocking pins are mostly junctions of crease
curves (junction + sliding vertex of its curve 29 / 35 % of the blocked collapses at 1 x / 2 x, junction + junction 23 / 29 %), not sampling-noise corners. The numbers are in the issue.
