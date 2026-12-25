# MeshOffsetThingi

`MeshOffset` (signed distance field + dual contouring, [design](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/MESH_OFFSET.md)) on real closed solids: Outward and Inward at a few
distances (fractions of the bounding box diagonal) on the seeded sample of the clean Thingi10K models that [MeshMiteredOffsetThingi](../MeshMiteredOffsetThingi/README.md)
uses; the planning, fetching and running are that benchmark's script (`thingi_offset.py`), so the same count, max-tris, fractions and modes give the same cases.
Nothing of the data is committed; the rows hold ids, sizes, verdicts and times, never a mesh or a coordinate.

One process is one case (model, mode, distance) and prints one JSON row. The verdicts:

| verdict | meaning |
|---|---|
| `ok` | `Success`, closed, finite, `MeshRobustRepair.NotCleanReason` empty (no degenerate triangle; `checkSelfIntersections: false` above 1M tris, logged as `not_clean_check = skipped_size`), `SelfIntersectionFree` and `BandCertified` |
| `empty` | `Status.Empty`: an inset that consumed the solid; a correct answer, left out of the rates |
| `defect` | `Success`, but one guarantee is not met (`defects`: not-closed, non-finite, not-clean, intersecting, band-uncertified: a point of the result is off the distance by more than the tolerance, missing-surface: `SurfaceComplete` is false) |
| `refused-input` | `InvalidInput`, `NotClosed` or `InsideOut`; a second column repairs the input with `MeshRobustRepair` and offsets again (`rep_*` fields) |
| `refused` | any other status (`Failed`, `GridTooLarge`, `NotResolved`, `Cancelled`) |
| `error`, `load-failed`, `timeout`, `process failed` | breakage of the case itself |

Also in a row: runtime and the phases of `PhaseMilliseconds`, the cell size, result triangles, degenerate triangles, `BandDeviation` over the distance, and for an `ok`
case the `MeshMiteredOffset` result of the same case (`ref_*`, budget 60 s) with the certified symmetric Hausdorff distance between the two over the distance
(`hd_over_d`). The two surfaces differ by design at convex corners (round against mitered), so that figure is a comparison, not an error. With
`summary ... --mitered <rows of a MeshMiteredOffsetThingi run>` the summary also cross-tabulates the verdicts against that run's (cases that time out there, wrong or refused).

For a `defect` with `band-uncertified` the row also holds `diag_*` fields (#2623): the sampled true band error over the distance at up to 300000 result points (largest, p99.9, share above the tolerance), and the kind of input feature nearest to the worst points. `--band-tol F` (a test hook of the tool, not passed by the driver) sets `BandTolerance` to `F * |Distance|` so that a case becomes band-uncertified for testing these fields.

For a `defect` with `missing-surface` (#2623) the case, which runs with `RefineMissingSurface = false`, runs once more in the same process with it, the default (`rm_*`: time, peak memory so far, certificate, what is still missing, refinement factor and the reason of a rejected round); the summary has a table of both.

Every row holds `dense_nodes`: the nodes the dense grid would need (default cell d / 4, the margin and shift of `MeshOffset`; a copy of its constants). For a `GridTooLarge` case the row also holds the probe of the sparse-band design (#2624): hierarchical Lipschitz pruning of F = d - sd from a coarse lattice (at most about 32 cells per axis) down to the cell, with `lip_levels`, `lip_coarse_cells`, `lip_survivors_per_level` (coarse to fine), `lip_finest_cells` (kept cells at the cell size), `lip_evaluations` (nearest-distance queries) and `lip_ms`; `lip_skipped` if the grid is too large to index. Run 48895030777/48895054378 (34 models at 0.5 % Outward): `dense_nodes` median 87.3M (p90 105.0M, max 107.6M), `lip_finest_cells` median 3.5M (p90 5.6M, max 8.4M), `lip_evaluations` median 9.3M (max 20.5M), `lip_ms` median 3.2 s (p90 5.5 s, max 8.9 s).

For a `NotResolved` Inward case the driver also runs two diagnostics (#2625; run 48888917065, 6 cases). `mc1_*` / `mc4_*` and `mc_ms` (`MultiCrossingProbe`, also forced on any Inward case with `--mc-probe`, a test hook): on a regular grid of the used cell (`mc1_`) and a quarter of it (`mc4_`), the node count (`*nodes`; `*skipped` where over 6M nodes or the 150 s budget), and the counts of grid edges that can hold two crossings of the inset surface, "hidden" (equal-sign end nodes, found by sampling) and "multi", the question whether a contourer with several crossings per edge would see the thin part; counts only, no geometry. `rt_*` (`RetryAtSuggested`): the same case again at the suggested cell with the node limits raised to the hard cap, `rt_status`, `rt_cell`, `rt_ms`, and for a result `rt_tris`, `rt_closed`, `rt_band_certified` (or `rt_error`).

```
dotnet build benchmarks/MeshOffsetThingi/MeshOffsetThingi.csproj -c Release
S=benchmarks/MeshOffsetThingi/thingi_sdf_offset.py
python3 $S plan cases.jsonl --count 300 --max-tris 20000          # --fractions 0.005,0.02,0.05 --modes Outward,Inward --shard I --shards K
python3 $S fetch ~/thingi-data cases.jsonl
python3 $S run cases.jsonl ~/thingi-data rows.jsonl --timeout 300
python3 $S summary rows.jsonl [--mitered mitered-rows.jsonl]
python3 benchmarks/MeshOffsetThingi/test_thingi_sdf_offset.py      # the summary, no network
```

On GitHub the workflow `mesh-offset-thingi.yml` (manual only, read-only token, GitHub-hosted) runs the shards and writes the summary to the step summary.
