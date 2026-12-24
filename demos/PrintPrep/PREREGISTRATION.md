# PrintPrep Pre-Registration

Status: **LOCKED for Stage 0 / Stage 1** (written before downloading or inspecting any Thingi10K model).

Any change to a tolerance, check formula, sampling rule, or parameter below creates a new `run_id` and a new version of `preregistration.json`. Historical run tables are never overwritten.

## Version `printprep-v2` (2026-12-21)

Registered on [#3248](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3248) before any run; the parameters below are unchanged. New against `printprep-v1`:

- Holes are placed on material (`FixturePlacement`), no longer at the centre of the bounding box.
- New status `Unusable`: a sealed cavity, no place for a hole, or a loose piece that a step added. `printprep-v1` reported these as `Pass`.
- The thin-wall count (`C2`, `MeshWallThickness`) starts below the wall minus the offset's own band deviation.
- `printable`, the verdict on the repaired solid (README, "What 'printable' means"), with the sample `data/random_order.csv` (seed 20261222, all files).
- The embossed text is gone from the chain (owner, 2026-12-22: not relevant), so the statuses below that name it are history.
- Files the reader refuses are told apart from files without a triangle.

## Purpose

PrintPrep prepares models for 3D printing under `demos/PrintPrep`. It stresses `geometry3Sharp` across a chained workflow on Thingi10K models without modifying library code. A defect counts only when its minimal procedural repro fails on current `master`.

## Normalization and Parameters

Values are loaded from `preregistration.json` (the SHA-256 of that file is recorded in every run report):

- `wall_thickness_ratio`: `t = 0.02 * D`, where `D` is the bounding-box diagonal of the repaired mesh.
- `layer_height_ratio`: `h = 0.005 * D` (uniform Z planes strictly inside `[z_min + 0.5 * h, z_max - 0.5 * h]`, capped at `max_layers = 200`).
- `extrusion_width_ratio`: `w = 0.004 * D`.
- `perimeter_count`: `3`.
- `infill_spacing_ratio`: `s = 0.02 * D`.
- `overhang_max_deg`: `45.0` (triangle normal dot `+Z` strictly below `-cos(45 deg)`).
- `offset_relative_cell_size`: `0.25` (default of `MeshOffset`).
- `offset_max_grid_nodes`: `64000000`.
- `offset_max_stored_nodes`: `10000000`.
- `slice_mode`: `copy_per_layer` (`MeshPlaneCut` receives an isolated copy per Z layer).
- `scale_exponents`: `[-10, -3, 0, 3, 10]` (applied via exact `Math.ScaleB(x, k)` after loading).
- `single_op_perf_flag_seconds`: `20.0` (matches repository policy).
- `per_model_timeout_seconds`: `120.0`.
- `prng_seed`: `20261220`.

Canary runs use the analytical parameters defined in the Canaries section below so closed-form reference numbers are exact integers or simple radicals.

## Measurable Checks

| Check | Property | Independent Oracle | Pass Criterion | Stages |
|---|---|---|---|---|
| `C1` | Watertight & self-intersection-free | `MeshRobustRepair.NotCleanReason` plus independent finite-coordinate, edge-valence, and orientation checks | `""` (empty), closed 2-manifold, consistent outward orientation, zero self-intersections | 1, 2, 3 |
| `C2` | Minimum wall `>= t - tol` | `MeshOffset.BandDeviation` certificate plus independent point-to-triangle signed distance from inner-shell vertices and centroids to outer surface (and `MeshWallThickness` `Methods.InscribedSphere` reporting in Stage 2) | Certified bound: `signed_dist <= -(t - BandDeviation)`. Operational tessellation margin: `signed_dist <= -(t - 0.02 * t)`. Both are reported separately. | 1, 2, 3 |
| `C3` | Hollowed volume = outer − inner | Independent exact `BigInteger` dyadic-rational signed-volume oracle (`sum(det(a,b,c)) / 6` on exact IEEE-754 mantissa times `2^e`) | `\|V(hollow) - (V(outer) - V(inner))\| / max(\|V(outer) - V(inner)\|, 1e-300) <= 1e-9` | 1, 2, 3 |
| `C4` | Slice area = exact solid cross-section area | Independent exact rational plane-triangle intersection polygon collector and exact shoelace area (zero shared code with `MeshPlaneCut`) | For every non-grazing layer: `\|A(slice) - A_exact(solid, z)\| / max(A_exact(solid, z), 1e-300) <= 1e-9`. Grazing layers (any vertex exactly on plane or any coplanar triangle) are reported separately and never dropped. | 1, 2, 3 |
| `C5` | Perimeters nest and do not cross | Independent exact 2D segment-intersection test, signed-area orientation check (outer CCW, hole CW), and containment tree depth check | Zero self-intersections, zero pairwise crossings, strict nesting at every inset depth, monotonic area decrease across inset levels | 2, 3 |
| `C6` | `2^k`-scaled input gives bit-identical layers | Exact `BitConverter.DoubleToInt64Bits` comparison after unscaling layer polygon vertices via `Math.ScaleB(x, -k)` | Identical ring count, vertex count, vertex order, and IEEE-754 bits across all `k` in `scale_exponents` | 1, 2, 3 |
| `C7` | Runtime ceiling | Per-stage wall-clock stopwatch | Flag any single op `> 20 s` (`PerfFlag`); abort model at `120 s` (`Timeout`) | 1, 2, 3 |
| `C8` | Printability checks consistency | Overhang (`45 deg`), thin walls (`MeshWallThickness.Methods.InscribedSphere`), layer-to-layer islands via `Clipper2Polygons.Difference` | Closed-form match on canaries; finite, deterministic output across repeated runs on real models | 2, 3 |

## Non-Bug Refusal Classifications

Refusals are tracked in their own columns and never merged into `Pass` or `Fail`:

- `Refused:TooThin`: `MeshOffset` returns `Status.Empty` (no interior point reaches depth `t`).
- `Refused:NotResolved`: `MeshOffset` returns `Status.NotResolved`.
- `Refused:GridTooLarge`: `MeshOffset` returns `Status.GridTooLarge`.
- `Refused:InputContract`: upstream input fails the called API's documented preconditions (for example, an open mesh passed directly to `MeshOffset` only happens if `MeshRobustRepair` failed — in which case blame stays at `MeshRobustRepair`).

## Canaries

1. **Cube canary:** `[0, 100]^3`, `t = 4`, `h = 2`, `w = 0.4`, `3` perimeters.
   - Exact outer volume: `1,000,000`.
   - Ideal flat-inset inner volume: `92^3 = 778,688`; ideal hollow volume: `221,312` (actual rounded-edge `MeshOffset` shell is checked with exact `C3` against `V(outer) - V(inner)` and compared analytically against the flat-inset upper bound).
   - Non-grazing slice planes include outer-cap layers (`z = 1.0`, `z = 99.0`, area `10,000`) and hollow-wall layers (`z = 50.0`, flat-inset reference area `100^2 - 92^2 = 1,536`).
   - Exact overhang bottom face area: `10,000` (fraction `1/6` of surface area); islands: `0`.
2. **Hollow sphere canary:** Procedurally subdivided icosphere, outer radius `R = 50`, inner radius `R_in = 46` (`t = 4`), subdivision level `3` (1,280 triangles per shell).
   - Exact `C3` check on the tessellated solid plus analytic convergence check against `(4/3) * pi * (R^3 - R_in^3)`.
   - Exact `C4` check on non-grazing Z planes plus analytic ring-area check `pi * ((R^2 - z^2) - max(0, R_in^2 - z^2))`.
   - Islands: `0`; overhang band verified against `-cos(45 deg)`.

## Thingi10K Sampling Plan

- Source: Thingi10K downloaded locally; zero mesh files committed.
- Committed sample lists contain only Thingi10K IDs, SHA-256 hashes, and stratum labels.
- Strata (fixed PRNG seed `20261220`): clean closed manifold, open or non-manifold, degenerate or duplicate faces, self-intersecting (`num_self_intersections > 0`), not PWN, multi-component, high triangle count (`50,000 < faces <= 200,000`), high triangle aspect ratio (`max_aspect_ratio > 1000`).
- Stage 1 and Stage 2 share the exact same 50-model list (`sample_50.csv`).
- Stage 3 uses a 500-model superset (`sample_500.csv`).
- Every model ID in the list produces exactly one JSONL result row (zero silent skips).

## Amendment 2026-12-20 (#3126): wall fallback for parts thinner than twice the wall

Census run 50616146087 (500 models, stage 2): all 90 `Refused:TooThin` models have a maximum inscribed radius below the wall `t` (independent probe; none reaches `t`, max 0.993 `t`), so `MeshOffset`'s `Empty` is correct and the refusal cannot be fixed by tighter offsets. Owner choice (2026-12-20): stage 2 retries the hollow step with `0.8 t`, `0.5 t`, `0.25 t` (first that is not `Empty`/`NotResolved`) and records `hollow_wall_used_over_requested`. A model that passes every stage with a reduced wall gets the overall status `Pass:ReducedWall`, never `Pass`. Below `0.25 t` it stays `Refused:TooThin`. Drain holes, text and the thin-wall check use the wall actually used. `preregistration.json` is unchanged (the fractions are constants in `Stage2Runner`); stage 1 keeps the refusal.
