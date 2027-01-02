# g3cli Mesh Commands

Detailed reference for mesh repair, exact booleans, remeshing, simplification, offsetting, wrapping, quad remeshing, tetrahedralization, UV atlases, and format conversion. See [../README.md](../README.md) for argument rules, JSON envelopes, and exit codes.

---

## `repair`

Repairs a mesh into a closed solid using `MeshRobustRepair` (`--method robust`, default) or `MeshAutoRepair` (`--method auto`).

```bash
# Default robust repair (exact resolve, then solidify / alpha wrap only if needed)
g3cli repair scan.obj scan_fixed.stl
#   -> "used_exact_resolve": true, "used_solidify": false, "fallback_reason": "self-intersections", ...

g3cli repair scan.obj scan_fixed.stl --no-exact-resolve
g3cli repair scan.obj scan_fixed.stl --method auto --tolerance 1e-5
g3cli repair scan.obj scan_fixed.stl --check-lost-components --no-alpha-wrap
g3cli repair scan.obj scan_fixed.stl --rounding-max-displacement 1e-6
```

### Robust Repair Options (`--method robust` only)

- **Pipeline switches & limits:** `--exact-resolve-max-pairs`, `--exact-resolve-max-pieces`, `--exact-resolve-rounds` (`1..64`), `--safe-rounding`, `--alpha-wrap`, `--simplify-alpha-wrap`, `--alpha-wrap-quality-pass`, `--wrap-relative-alpha` / `--wrap-relative-offset` (`1..1e6`), `--wrap-target-triangles` / `--wrap-target-factor` / `--wrap-target-max-distance`, `--check-lost-components`, `--reject-topology-change`, `--passthrough-clean-parts`, `--separate-fraction` (`(0, 1)`), `--measure-result-iou`.
- **Exact-stage SafeRounding options:** Same 7 options as `boolean` (`--rounding-max-displacement`, `--rounding-ulp-factor`, `--rounding-absolute-tolerance`, `--rounding-max-pair-tests`, `--rounding-defect-scale`, `--rounding-max-growth`, `--strict-rounding`). A failing `--strict-rounding` rejects the exact stage (`exact_resolve_reason`) and continues to fallback stages; post-separation rounding uses the relative bound only.
- **Scale disparity:** If far-apart parts make the clean-check degenerate threshold engulf real triangles, `repair` fails with `operation_failed` (`result_code: "scale_disparity"`) and writes nothing.

- **Options are checked first:** `--min-volume-iou` must be in 0..1, and all repair options must be in range with either method; `--method auto` ignores the robust-only ones and names them in `warnings`.
- **`--self-intersections=false`** only skips the exact self-intersection count in the reported `input_mesh` / `mesh` metrics (`not_clean_reason` then reads "self-intersections not checked"); the repair itself always checks and resolves self-intersections (#1834). For `--method auto`, if the result is not clean (checked exactly, whatever the flag), `warnings` has "the repair result is not clean: <reason>"; `--method robust` refuses unclean results with `operation_failed` (#2733).
- **Hollow spaces with `--method auto`:** `hollow_spaces_kept`, `hollow_spaces_doubtful` (kept, but maybe solids that are only turned wrong in the file: its other parts are turned both ways, the wall reaches out of its solid, or the space was open to the outside and got a lid) and `hollow_spaces_unclear` (filled, too little of the wall was left); the last two also give a warning.
- **`--refuse-filled-hollows`** (default `true`): `--method robust` puts the wall of a hollow space that the repair filled back into the result; where it cannot, it fails with `operation_failed` (`result_code: "hollow_filled"`) and writes nothing. `false` writes the result and only counts them (`hollow_spaces_filled`).
- **`--wrap-input`** (default `filled_spaces`): which files get an outer shape around their surfaces (the alpha wrap of the file as it is) in place of a repair: by default files whose repair is refused and those where the grid step filled a large open space. `surface_files_and_failures` also takes files that are mostly surfaces without thickness and those whose repair loses surface; `surface_files` only the first of these; `none` none, so a refused repair ends as an error. The shape closes narrow gaps and can fill rooms with small doors: do not take it for the original solid. Details: [the guide](../../../docs/guides/repair-and-wrapping.md).
- **`--max-lost-surface-share`** (default `0.1`): `--method robust` fails with `operation_failed` (`result_code: "surface_lost"`) and writes nothing where more than this share of the input's surface is gone; `gone_surface_share` is the share. `1` writes the result in any case.
- **Clean input:** a `robust` input that is clean as a whole (one or more parts) is returned as it is (`result_path: PassThrough`; `volume_iou` and `phase_milliseconds` are empty) unless `--tolerance` is set.

- **`--refuse-wrap-missing-volume`** (default `false`): refuses an alpha wrap that leaves out more than 5 % of the input's solid (`result_code: "wrap_missing_volume"`), after a try with alpha and offset x2 and x4. The measured share is `wrap_missing_volume_share`.

### Additive Result Fields (`repair`)

- `result_path`: winning stage (`PassThrough`, `Repair`, `ExactResolve`, `Solidify`, `AlphaWrap`).
- `result_code` / `exact_resolve_code`: structured codes (`scale_not_finite`, `scale_disparity`, `outside_range`, `no_area`, `lost_far_part`, `lost_far_open_part`, `lost_separate_part`, `lost_hollow_space`, `wrap_too_coarse`, `nesting_ambiguous` (an outward inner shell fills more than half of the shell around it), `hollow_filled` (see `--refuse-filled-hollows`), `inside_out_part_lost`, `thin_shell_wrap` (the alpha wrap is a thin shell around an open surface, refused), `solidify_too_coarse` (the solidify did not keep a part its grid does not resolve: a blob, a speck or a merge, refused), `wrap_part_not_kept` (the same check for the alpha wrap; its text is in `wrap_reason`), or `null`).
- `result_code` can also be `open_surface_input` or `open_surface_lost`: the library's `RefuseOpenSurfaces`, which no option here sets.
- `new_surface_needed` (a further `result_code`): only an alpha wrap or a solidify would close the mesh, and `MeshRobustRepair.NewSurfaceFallback` is off. The commands leave it on.
- A refused `repair` (`operation_failed`) names the separate parts of the input that its result lacks: `lost_part_count`, and `lost_parts` with the 20 largest (`triangles`, `open`, `hollow`, `area_share`, box `min` / `max`). The message has their number and share. Pieces of fewer than 4 triangles, close to the result or touching another piece's box can be lost without being listed; `lost_part_count` is `null` where no parts were looked for (one part, no result).
- `result_losses`: what the result is known to have lost of the input: `outer_surface` (surface of a solid, eg a thin wall), `open_surface` (eg an open sheet), `narrow_space` (a filled gap), `body` (a whole closed body), `open_space_filled` (space that the input leaves open may be filled), `divided_space`, `thickened_surface`, `enclosed_space`, `unclear_hollow_space` and `thin_new_wall` (below), or empty. A loss also adds a warning; the exit code stays 0. Limits: [repair guide](../../../docs/guides/repair-and-wrapping.md). `qa` has the same fields in `repair_actions`.
  - `thickened_surface`: surface without thickness, eg a flat sheet, became a thin plate; its share of the area is `thickened_surface_share`; or the whole result is a solid around the surfaces of the file, see `input_wrap_reason`.
  - `enclosed_space`: space that the input's surface encloses is empty in an alpha wrap. Its solid is lost, or it was air, eg in a lampshade: look at it. Its share is `wrap_missing_volume_share`.
  - `divided_space`: a space that the file closes on all sides is partly solid, eg a notch with its own walls and faces over it; at least `divided_space_share` of the volume is wrong.
  - `unclear_hollow_space`: a closed wall is that of a hollow space or a body stored inside out, and the input does not say which: `walls_across_bodies` of them lie in several bodies together, `walls_under_a_hole` under a hole of the surface around them. Or the result has `hollow_spaces_doubtful` hollow spaces that the input does not clearly have: open to the outside there, or in a shell whose triangles run both ways.
  - `thin_new_wall`: the repair made a thin wall that the input does not have, eg a sheet across a bore or a window; its share of the result's area is `thin_new_wall_share` (`null` if not measured, eg for a result of the grid step). It may be wrong: look at it. A smaller sheet or a filled bore is not seen.
- `lost_surface_share` / `lost_open_surface_share`: the lost surface's share of the input's area (`null` if not measured). `gone_surface_share`: the part of it that is far from the result (`null` where the lost share is within `--max-lost-surface-share`). A refused `repair` has these fields too.
- `lost_piece_length` / `filled_piece_length`: the longest connected piece of the input's visible surface that is gone, or that lies inside the result because the space before it was filled, as a share of the input's diagonal (`null` if not measured). From 0.05 on, `result_losses` has `outer_surface` or `open_surface`, or `narrow_space`, and the warning gives the length.
- `input_wrap_reason`: why the alpha wrap of the file as given took the place of the repair, eg the reason why the repair was refused; `null` if it did not. It adds a warning that the result is a rough shell and no repair. `--wrap-input none` turns this off, and so does `--alpha-wrap=false` as long as `--wrap-input` is `filled_spaces`.
- `next_step`: what to try next where the repair lost surface because the file has wide openings, open sheets or parts that do not join exactly (`--wrap-input surface_files_and_failures`); `null` otherwise. It adds a warning.
- `exact_resolve_rounding` and `separated_rounding`: SafeRounding counts for the two exact-stage rounding passes.
- `genus_before` / `genus_after`: warns when exact resolve alters component genus.
- `bodies_put_back`, `bodies_lost`: closed bodies of the input that the grid stages had lost or left with holes and that were put back, and those missing in the result.
- `parts_changed`: separate parts of the input that the result does not have as they were (null: not measured): only a remnant is left, eg of a small box beside a far larger body that came out flat (`body` in `result_losses`, unless lost surface is named there), a very thin plate or pin lost solid (`outer_surface`), or a thin gap is filled (`narrow_space`).
- `hollow_spaces_put_back`, `hollow_spaces_filled`, `thin_hollow_spaces_filled`, `unclear_shells_filled`, `walls_across_bodies`: hollow spaces of the input whose walls were put back, those still filled, how many of these are gaps at rounding level (up to 1/100,000 of the body around them, no refusal), and filled inner shells that run the same way as the solid around them (the input does not say which they are). The last counts walls that lie in several bodies together: hollow spaces or bodies inside out.
- `loose_triangles_left_out`: loose triangles beside clean parts that enclose nothing and are not in the result (with a warning).
- `solidify_resolved`, `lost_parts_put_back`: what completed a result that would have been refused: crossings of the grid contour resolved exactly, and how many missing solids of the input were repaired by themselves and put back.
- `result_volume_iou` (with `--measure-result-iou`), `robust_options`, `exact_resolve_rounds_used`, `passed_through_triangles`, `used_alpha_wrap`, `alpha_wrap_simplified`, `wrap_reason`, `alpha_wrap_quality_improved`, `alpha_wrap_target` / `alpha_wrap_target_reached` / `alpha_wrap_target_limit`, `alpha_wrap_min_angle` / `alpha_wrap_max_angle` / `alpha_wrap_share_above_170`, `used_input`, `result_reason`, `phase_milliseconds`.

---

## `boolean` & `resolve`

- `boolean` (`ExactMeshBoolean`): exact binary or n-ary (`--more "c.stl;d.stl"`) `union`, `intersection`, `difference` (first minus others), `at_least --k K`, or `xor` (odd positive winding count; parts touch along crossing curves with duplicated vertices).
- `resolve` (`ExactMeshBoolean.Resolve`): removes self-intersections, nested shells, and duplicate faces in one mesh, automatically reorienting inconsistent components by area majority.

```bash
g3cli boolean part.stl tool.stl cut.3mf --op difference
g3cli boolean --a a.obj --b open.obj --output ab.glb --op union --allow-open
g3cli boolean a.stl b.stl all.stl --op union --more "c.stl;d.stl"
g3cli boolean a.stl b.stl two.stl --op at_least --k 2 --more c.stl
g3cli boolean a.stl b.stl odd.stl --op xor --more c.stl
g3cli boolean a.stl b.stl fast.stl --op union --no-safe-rounding
g3cli resolve assembly.off solid.ply --simplify-flat-regions false
g3cli resolve site_utm.stl solid.stl --strict-rounding
g3cli resolve site_utm.stl solid.stl --rounding-ulp-factor 0 --rounding-absolute-tolerance 1e-3
```

### Open Inputs (`--allow-open`)

An input that is not closed (in the winding number sense: every edge used equally often in both directions) fails with `operation_failed` and `OpenInput` in the message, which names the inputs by index. This is the default since 2026-11-23 (before, open inputs were accepted), as for `ExactMeshBoolean.AllowOpenMeshes`. `--allow-open` accepts them and classifies them by the generalized winding number above 1/2: a deep open shell still encloses, a flat open cutting surface usually cuts nothing and the first input comes back unchanged. `resolve` repairs one mesh and takes open inputs as before.

### Orientation & SafeRounding Options

- **Orientation (`boolean`):** Closed inputs with flipped faces fail with `inconsistent_orientation` unless `--orientation area_majority` is passed; `--orientation by_nesting` orients an embedded input that is closed modulo 2 by the parity of the crossings of one exact ray per component (the solid is what the surface encloses); `--count-inside-out` reports `boolean.inside_out_cells`.
- **Models stored inside out (`boolean`):** a closed input, or a closed part of it, that is stored inside out fails with `inside_out_input` where the result would lack its solid; `--no-refuse-inside-out` takes the inputs as given (also `at_least` and `xor` do).
- **SafeRounding (on by default):** `--no-safe-rounding` disables repair after rounding (`boolean.rounding: null`). Tuning options: `--rounding-max-displacement` (default `1e-5` of diagonal), `--rounding-ulp-factor` (default `256`, for large/UTM coordinates), `--rounding-absolute-tolerance`, `--rounding-max-pair-tests` (default `5M`), `--rounding-defect-scale` (`20000`), `--rounding-max-growth` (`4`), `--strict-rounding` (fails with `rounding_not_clean` rather than writing defects). The last stage, which cleans what the repair leaves, has a limit of its own: a result can be clean although `evaluation_limit_reached` is true.

### Additive Result Fields (`boolean` / `resolve`)

- `boolean.status` (`success`, `open_input`, `invalid_input`, `rounding_not_clean`, `inconsistent_orientation`, `inside_out_input`), `boolean.safe_rounding`, `boolean.rounding_clean`, `boolean.contacts`, `boolean.reoriented_triangles`, `boolean.counts` (`null` on early failure).
- `boolean.rounding`: `initial_intersections`, `remaining_intersections`, `initial_false_contacts`, `remaining_false_contacts`, `remaining_crossed_contacts`, `vertex_removals`, `max_drift`, `max_length`, `smallest_rejected_drift`, `remaining_defect_at` (`[x, y, z]` or `null`), `scale_disparity`, `scale_not_finite`, `evaluation_limit_reached`.
- On failure (`operation_failed`): `boolean_status`, `boolean_error`, and the `boolean` object.

### Volume Gradient (`--volume-gradient`)

`boolean ... --volume-gradient <out.csv|out.json>` also writes the gradient of the volume of the exact result (before
rounding) with respect to every input vertex (`BooleanVolumeGradient`, [guide](../../../docs/guides/booleans-more.md#volume-gradient-booleanvolumegradient)).
The option is off by default; without it the boolean runs as before. It turns on `ExactMeshBoolean.RetainClassification`,
which does not change the result. Every input must be closed.

```bash
g3cli boolean part.stl tool.stl cut.stl --op difference --volume-gradient grad.csv
g3cli boolean a.stl b.stl u.stl --op union --more c.stl --volume-gradient grad.json
```

- **`.csv`:** one row per input vertex, `mesh,vertex,x,y,z,gx,gy,gz,bx,by,bz`. `mesh` is the input index (0 for `a`, 1 for
  `b`, then `--more` in order). `vertex` is the 0-based id in the mesh as read (for STL, of the welded vertices: match by `x y z`), `x y z` its position, `g*` the entry
  dV/dx and `b*` its error bound per component (|exact - g| <= b). A vertex of no kept piece has the entry 0.
- **`.json`:** `{volume, volume_bound, contacts, vertices: [{mesh, vertex, position, gradient, bound}, ...]}`.
- **Result field `volume_gradient`:** `output`, `format`, `rows`, `volume`, `volume_bound`, `contacts`.
- **`contacts`:** the flush regions where faces of several inputs overlap in one plane, where the volume has a kink. Each
  has `meshes`, `sheets`, `area` and `alternatives`. The gradient is the branch the exact result realizes. Each
  alternative is a sparse change `[{mesh, vertex, value, bound}, ...]`: added to the gradient, it gives another branch.
- **Errors:** an open input (with `--allow-open`) fails with `operation_failed`, adds `volume_gradient_error` to the
  result, and writes neither file. Another extension fails with `unknown_format`, and a missing directory or a path that
  is a directory with `write_error`, all before the boolean runs. The gradient goes to a new temporary file next to it,
  moved into place after the mesh is written: if the mesh write or the move fails (`write_error`), neither file is left.
- **Smaller option than a new command:** it reuses the inputs, the operations (n-ary, `at_least`, `xor`), the orientation
  and the rounding options of `boolean` (and of its MCP tool, `volume_gradient`), and needs no second arrangement.

### Volumetric Moments & SE(3) Gradients (`--moments-gradient`, `--se3-pivot`)

`boolean ... --moments-gradient <out.json> [--se3-pivot "x,y,z"]` computes certified interval enclosures for volumetric moments ($V$, first moment $M_1$, center of mass, second moment $M_2$, central second moment, unit-density inertia tensor about center of mass), per-mesh $SE(3)$ rigid-body translation and rotation gradients about `se3_pivot` (default `0,0,0`), flush contact regions, and per-vertex gradients of $V$, $M_1$, and $M_2$ (`BooleanVolumeGradient` with `ComputeFirstMoment = true`, `ComputeSecondMoment = true`). Available on both CLI (`--moments-gradient`, `--se3-pivot`) and the MCP `boolean` tool (`moments_gradient`, `se3_pivot`).

```bash
g3cli boolean housing.stl cutout.stl out.stl --op difference --moments-gradient moments.json --se3-pivot "1,0.5,0.5"
```

- **`.json` file:** `{se3_pivot, volume, volume_bound, moment_origin, first_moment, first_moment_bound, center_of_mass, center_of_mass_bound, second_moment, second_moment_bound, central_second_moment, central_second_moment_bound, inertia_tensor, inertia_tensor_bound, se3_gradients: [{mesh, volume, first_moment, center_of_mass, second_moment, inertia_tensor}, ...], contacts, vertices: [{mesh, vertex, position, volume_gradient, volume_bound, first_moment_gradient, first_moment_bound, second_moment_gradient, second_moment_bound}, ...]}`.
- **Result field `moments_gradient`:** `output`, `format`, `rows`, `se3_pivot`, all scalar/vector/tensor values and certified bounds, `se3_gradients`, and `contacts`.
- **Zero-straddling volume (sliver):** if the certified volume interval straddles 0 without being exactly 0, the run still succeeds, but `center_of_mass`, `central_second_moment` and `inertia_tensor` are 0 with infinite bounds. JSON has no infinity, so `center_of_mass_bound`, `central_second_moment_bound` and `inertia_tensor_bound` (and the infinite bounds inside the `center_of_mass` and `inertia_tensor` entries of `se3_gradients`) are written as `null`, and the overflow check of the SE(3) pullbacks is skipped for the center of mass and the inertia tensor (it still runs for the volume, the first and the second moment).
- **Errors & atomicity:** non-`.json` extension (`unknown_format`), invalid `--se3-pivot` (`invalid_arguments`), missing directory or directory target (`write_error`) all fail before the boolean runs; open inputs or overflowing $SE(3)$ pullbacks fail with `operation_failed` (`moments_gradient_error`) and leave neither mesh nor JSON file behind. Pre-existing target files are backed up before replacement and restored if a write or move fails.

---

## `remesh`

Isotropic remeshing (`Remesher`, `MeshConstraintUtil`) preserving boundaries, creases, and sharp vertices.

```bash
g3cli remesh part.stl part_remeshed.obj --edge-length 0.5 --crease-angle 40 --deviation
g3cli remesh part.stl part_remeshed.obj --min-quality 0          # disable quality guard
g3cli remesh part.stl part_remeshed.obj --safe                   # min-quality 0.2 + PreventSelfIntersections
g3cli remesh part.stl part_remeshed.obj --sharp-vertex-angle 0   # disable sharp-vertex pinning
```

- `--min-quality` defaults to `0.2` in `g3cli` (set `0` to disable, e.g., for very thin walls below edge length). With it, collapses and valence flips that turn a triangle away from the surface around the edge are rejected (issue #1441: triangles facing into a smooth surface; measured on jittered spheres, not a guarantee). This changed the output of `remesh` with `--min-quality` above 0.
- `--sharp-vertex-angle` defaults to `75` degrees (`sharp_vertices_pinned` in output).
- Without `--safe` the remesh runs without the self-intersection guard and tests the result; only if it has a crossing the input did not have, the input is remeshed again with a test after each pass and the guard near the crossings a pass made, within a work budget of 19.4M exact tests (`GuardedRemesh`; `self_intersection_guard` in the output: `Unguarded`, `GuardedRerun`, `GuardedRegionRerun`, `RerunBudgetExceeded`, `InputIntersecting`; a warning for the last two).
- A rerun stopped by the budget is followed by reruns with the guard only near the crossings, kept only if clean and not much farther from the input. `--guard-work-budget N` changes the budget (0 = none); `--guard-fallback false` switches the check and rerun off.
- `--keep-gaps` (default true, `false` = off) is `Remesher.KeepNarrowGaps`: narrow gaps stay open and thin walls keep their thickness more often, with about 12 % more triangles (`keep_gaps` in the output).
- `--safe` enables `Remesher.ApplySafePreset()` (`MinTriangleQuality = 0.2` + `PreventSelfIntersections`; reports `self_intersections_rejected`).
- `input_distance_found` (the largest distance found from the input to the result), `volume_ratio` (closed meshes, else null), `open_area_ratio` (parts with a border, else null), `worst_part_volume_ratio` (closed parts), `worst_part_area_ratio` (open parts), `parts_lost`, `parts_not_measured` and `surface_lost` say whether the result still has the input's shape (`RemeshLoss`).
- A warning follows unless every point of the input is shown to lie within one edge length of the result, or if the volume of the mesh or of a closed part, or the area of an open part, changed by more than 25 %, eg with `--crease-angle 0` on a thin plate. The exit code stays 0. From 5 % change of `volume_ratio` or `open_area_ratio` on, a warning names the share that is left. A mesh with a border has no `volume_ratio`; for its closed parts look at `worst_part_volume_ratio`.
- Passes that would turn a closed component inside out are rolled back (`rejected_passes`). If the mesh has other parts, only the ones that turned stay as they are (`parts_kept_back`, with a warning) and the rest is remeshed. `unchanged` says that the result is the input (null with `--safe` or `--guard-fallback false`). Warns if target edge length exceeds `4×` estimated wall thickness.

---

## `simplify`

QEM edge-collapse simplification (`Reducer`, `PartitionedReducer`) targeting triangle count, ratio, quadric error, or edge length.

```bash
g3cli simplify scan.ply scan_small.ply --ratio 0.1 --deviation
g3cli simplify scan.ply scan_small.stl --triangles 5000
g3cli simplify big.ply big_small.ply --max-error 1e-6 --partitioned --threads 4
```

- `--partitioned` requires `--max-error` (squared distance) and reduces 8 fixed slabs in parallel deterministically across `--threads` (`used_partition: true`; falls back to serial with a warning below 20,000 triangles; boundaries stay near their place, but their vertices move).
- From 500,000 triangles on, `--triangles`, `--ratio` and `--max-error` work on all cores, with the same result on any number of cores (`Reducer.PatchMode`).
- **The shape comes before the count (`--keep-shape`, default true):** with `--triangles` and `--ratio`, a result that would be more than 2 % of the model's size off, or 5 % of its volume, gets more triangles instead, with a warning. `--keep-shape false` keeps to the count. `shape_check` says `Kept`, `KeptByRepeat`, `Lost` or `NotChecked`.
- **Self-intersection check:** if the reduced mesh has more crossings than the input, the input is reduced again with the guard (`Reducer.CheckSelfIntersections`); `self_intersection_check` says `Clean`, `Repeated`, `CrossingsLeft` or `NotChecked`. Not with `--partitioned`.
- **Warnings (#1836):** the result is checked after the reduction: if it is not clean (exact check) although the input was, or it stays above the `--triangles` or `--ratio` target, or it has lost its shape (2 % of the model's size, 5 % of a closed volume), `warnings` says so (exit code unchanged, 0).

---

## `offset`

Signed distance offset (`--distance > 0` outward, `< 0` inward) of a closed mesh.

```bash
# Default method: sdf_mc (MeshSignedDistanceGrid + MarchingCubes)
g3cli offset part.stl part_offset.stl --distance 0.5 --cell-size 0.1
g3cli offset part.stl part_offset.stl --distance 0.5 --relative-cell-size 0.005 --root-mode linear_edges

# Certified dual-contouring offset (gs.MeshOffset)
g3cli offset part.stl part_offset.stl --distance 0.5 --method mesh_offset
```

- **`--method sdf_mc` (default):** `--cell-size` / `--relative-cell-size` (default `0.01` of diagonal), `--max-cells`, `--root-mode` (`single_lerp`, `lerp_steps`, `bisection`, `linear_edges`). `linear_edges` fails with `offset_status: "linear_edges_precondition"` without writing on precondition violations. Always reports `enclosure_claim: "none"`.
- **`--method mesh_offset`:** Dual-contours the exact distance field (default cell `|distance| / 4`, max `|distance| / 2`; `--max-cells` up to `2^28` (it also bounds the stored nodes of the sparse grid, which runs where the dense grid exceeds it, #2624); refuses `--root-mode`/`--root-steps`). Reports `enclosure_claim: "band"`, `band_deviation`, `band_certified`, `uncertified_triangles`, `surface_complete`, `missing_bound`, `missing_points`, `missing_thin_points` and `missing_thin_distance` (parts much thinner than a cell), and exact `self_intersection_free`. `band_certified` needs the result within half a cell of the offset and all of the offset surface in the result. `--refine-uncertified` (off by default) and `--fallback-to-finer-cell` (on unless `false`) help with the first. Missing surface is contoured again on finer cells by default (`--refine-missing-surface false` turns that off), within a limit on the work (`--max-missing-refine-cells`, default 1000000, mostly 10 to 40 s; `0`: none); what stays missing is reported, and a part missing farther than the distance is an error (`offset_status: "large_part_missing"`, nothing written). `offset_status: "empty"` (`operation_failed`, nothing written) means that nothing is left (proven from the distances at the grid nodes). An inset that may have left a part thinner than about a cell between the nodes first refines the cell (twice, within `--max-cells` and a refinement budget of 4 million nodes); if the part is still not found the status is `not_resolved` (`operation_failed`) and the message gives a `cell_size` to try, and says so when `--max-cells` or the budget stopped the refinement (raise `--max-cells`) (#1597).

---

## `wrap`

Alpha wrap (`MeshAlphaWrap`) enclosing any mesh or soup in a closed, 2-manifold surface.

```bash
g3cli wrap scan.obj wrapped.stl                                          # library defaults (diag/20, diag/600)
g3cli wrap assembly.off wrapped.stl --relative-alpha 40 --relative-offset 1000
g3cli wrap scan.obj wrapped.stl --alpha 0.5 --offset 0.02 --max-steiner-points 500000
g3cli wrap part.stl wrapped.stl --pull-pinch-points
g3cli wrap part.stl fitted.stl --relative-alpha 40 --fit-to-input
g3cli wrap dense.stl budgeted.stl --relative-alpha 100 --max-estimated-triangles 50000 --max-alpha-coarsening 2.0
```

- **Opt-in options (library defaults off / `0`):**
  - `--fit-to-input`: for the model itself (volume, simulation, print) instead of a shell around it (clearance, mould, envelope): the surface moves onto the input and is refined at inner corners and curves. Returns `fit_report` with the mean and largest distances in both directions before and after, the triangle counts and `kept_plain_wrap` (with a warning) if the plain wrap was nearer to the input. The result no longer encloses the input; gaps the wrap closed stay closed. At `point_limit_reached` it does not run (warning).
  - `--pull-pinch-points`: resolves pinch points by pulling projected circumcenters back to separation depth (at most `2 * offset`).
  - `--max-estimated-triangles <n>` & `--max-alpha-coarsening <f>`: raw-size triangle budget coarsening `alpha` and `offset` together (`max_alpha_coarsening` is `0` or `>= 1`, requires `max_estimated_triangles > 0`).
  - `--measure-lost-surface`: says how much shape the wrap closed over (below), eg to choose alpha. The wrap is the same.
  - `--timeout-ms <ms>`: cooperative cancellation limit wired to `MeshAlphaWrap.CancelF` (`0` = no extra limit; over MCP the server's `--timeout-ms` also applies, shorter wins); expiry returns `cancelled` (exit `5`) without writing `output`.
- **How much shape it closed over (`--measure-lost-surface`):** `lost_surface_share` is the share of the input's visible surface that the wrap does not follow: farther away than the offset plus 0.5 % of the diagonal, or near only on the far side of a wall (`null` if there is no triangle with an area). `lost_surface` is `true` above 0.15 %, with a warning; it says how much was closed, not that it is wrong. At the default alpha (`diag/20`) that is the case for nearly every real part; see the [guide](../../../docs/guides/filling-and-wrapping-reference.md#how-much-shape-the-wrap-closed-over-measurelostsurface).
- `wrap_status: "point_limit_reached"` succeeds (`ok`) with a warning (valid wrap with less detail); other non-success statuses return `operation_failed` with `wrap_status`. Reports `used_alpha`, `used_offset`, `estimated_triangles`, `alpha_coarsening`, optional `fit_report`, counts, and phase timings.

---

## `passage_wrap`

Clearance-certified alpha wrap (`PassageWrap`, `PassagePin`) that automatically picks the coarsest `alpha` keeping every test pin (polyline axis and radius) open outside the wrap, optionally simplifies, and certifies every pin a posteriori.

```bash
g3cli passage_wrap part.stl wrapped.stl --pins '[{"axis":[[0,0,-2],[0,0,2]],"radius":0.4}]'
g3cli passage_wrap part.stl wrapped.stl --pins @pins.json --offset-ratio 30 --max-triangles 100000
```

- **`--pins` (required):** JSON array `[{"axis": [[x,y,z], ...], "radius": r}, ...]` or `@file.json` reading that JSON from a regular file (up to 4 MB, 1024 pins, 10k points/pin, 50k points total; finite coordinates in `[-1e100, 1e100]`, `radius > 0`; `@file.json` must not be the same path as `output`). Pins whose clearance cannot be certified above the CLI safety floor within the pre-check split budget are refused with `invalid_arguments`.
- **Options:** `--offset-ratio` (`alpha / offset`, `[3, 100000]`, default `30`), `--max-triangles` (`0` = none; fails with `budget_exceeded` without wrapping rather than coarsening past the pins), `--max-alpha-limit`, `--no-simplify`, `--fallback-factor` (`[0.5, 1)`, default `0.8`), `--max-fallback-steps` (`0..10`, default `3`), `--pull-pinch-points`, `--deviation`, `--self-intersections`, `--binary`, `--timeout-ms` (`0` = no extra limit; cooperative cancellation wired to the pre-check and `PassageWrap.CancelF`, returning `cancelled` with exit `5` and no output).
- **Outputs & failure handling:** Succeeds only when every pin passes the certified a posteriori check (`all_passed: true`), returning `passage_status`, `wrap_status`, `alpha`, `offset`, `bound_alpha`, `estimated_triangles`, `fallback_steps`, `simplified`, `bound_premises_held`, `first_attempt_failed_check`, `pin_results[]` (`input_clearance`, `clearance_low`, `clearance_high`, `axis_outside`, `passed`), `counts`, and mesh metrics. On `pin_blocked_by_input`, `budget_exceeded`, `wrap_failed`, `passage_not_kept`, or `invalid_input`, returns `operation_failed` with diagnostic fields and writes nothing to `output`.

---

## `sweep`

Exact polyhedral translational swept volume (`ExactMeshSweptVolume`, `M ⊕ polyline`) of a closed, outward-oriented tool mesh along a single translation or piecewise-linear polyline. Rigid rotations are not implemented in this version.

```bash
g3cli sweep tool.stl swept.stl --dx 3 --dy 0 --dz 0
g3cli sweep tool.stl swept.stl --path '[[0,0,0],[3,0,0],[3,0.5,0],[0,0.5,0]]'
g3cli sweep tool.stl cut.stl --path @path.json --subtract stock.stl
```

- **Path (required, pick one mode):** Either a single translation (`--dx`, `--dy`, `--dz`, finite in `[-1e100, 1e100]`) or `--path` (inline JSON `[[x,y,z], ...]` or `@file.json`, up to 4 MB and 50,000 waypoints; `@file.json` must differ from `output`).
- **Subtraction (`--subtract <mesh>`):** Builds the unrounded world-space 2-cycle (`BuildExactSweepCycle()`) and subtracts it from the workpiece in one `ExactMeshBoolean(Difference)` with one final rounding. Cannot be combined with `--track-segments`, and `<mesh>` must differ from `output`.
- **Options:** `--safe-rounding` (default `true`), `--simplify-flat-regions` (default `true`), `--track-segments` (default `false`), `--batch-segments` (default `16`, `0` = single arrangement), `--max-pieces` (default `0`), `--repair-retry-orders` (`0..3`), `--self-intersections`, `--binary`, `--timeout-ms` (cooperative cancellation, exit `5` with no output).
- **Outputs & failures:** Reports `mode` (`"sweep"` or `"subtract"`), `waypoints`, `segments`, `cancelled_triangle_pairs` (`null` in `subtract` mode), `used_batched_tree`, `contacts`, `rounding_clean`, `sweep_status`, optional `boolean` (in `subtract` mode), `input_mesh`, and `mesh`. Failures return `operation_failed` with `sweep_status` and write nothing.

---

## `quad`

Quad-dominant or opt-in pure-quad remeshing (`QuadRemesher`, `IntegrableFrames`, `PolyMeshIO`).

```bash
g3cli quad part.stl part.obj --edge-length 2.5
g3cli quad smooth.stl smooth_quads.obj --edge-length 2.5 --size-adaptation scale
g3cli quad part.stl part_pure.ply --edge-length 2.5 --pure-quads
```

- **Formats:** Output must be `.obj` or `.ply` (`--binary false` for ASCII PLY). Triangle-only formats fail with `unknown_format`.
- **`--edge-length`:** Defaults in CLI to `max(diagonal / 30, 2 * meanEdge)` (`used_edge_length`).
- **Opt-in field & sizing options (library defaults off / `0` / `30`):**
  - `--size-adaptation off|scale|scale_and_rotation`: runs `IntegrableFrames` for closed smooth shapes (applied only when curl drops by at least 20 %; can be combined with `--pure-quads`).
  - `--curvature-alignment <num>`: principal-curvature alignment weight (`>= 0`).
  - `--align-creases` / `--crease-angle <deg>`: align the cross field with crease edges above `crease_angle` (`0..180`).
  - `--corner-angle <deg>`: boundary corner threshold (`0..180`) for pinning boundary vertices as lattice corners.
- **`--pure-quads` (closed meshes only):** On fallback, writes the quad-dominant mesh with `pure_quads_fell_back: true`, a warning, and `pure_quad_status` naming the first failed check (open meshes give `flow_infeasible`).
- **Check of the result:** a result that is folded, has degenerate faces or lies farther from the input than one edge is run again at 0.85 and 0.75 of the edge (`finer_scale` below 1: that run was taken); if it stays folded the command fails with `quad_status: "not_clean"` and writes no file. One that stays too far off or has degenerate faces is written with a warning (`not_clean_reason`, `result_distance_edges`, `folded_faces`).
- **Lost volume and crossings:** `volume_ratio` is the volume of the final result over that of the input (`null` if one is not closed), `result_self_intersections` the pairs of crossing triangles. Clean closed results below `0.90` first try the library's wall-keeping volume fallback (unless `--pure-quads`). Neither is part of `not_clean_reason`; a final volume change of more than 10 % and any crossing give a warning. One number for the whole mesh does not show a thin rib lost on a large body.
- **Thin-wall failure hint:** closed thin-wall refusals (`no_faces` or `not_clean`) include `suggested_edge_length` in failure details when available (a starting point: 3 of 10 refused Thingi10K models close at it, 5 of 10 at it or at 0.7 or 0.5 times it).
- Reports `quad_status`, `size_adaptation` / `size_adaptation_applied` (`curl_before`, `curl_after`, `min_spacing`, `max_spacing`), `pure_quad_status`, `faces` (`total`, `quads`, `non_quads`, by sides), `irregular_vertices`, `closed`, `manifold`, `quad_quality` (`median`, `p95`, `p99`, `max` for corner deviation and aspect), and `timings_seconds` (including `size_adaptation`).

---

## `tetmesh`

Tetrahedral meshing (`MeshTetrahedralization`, `TetMeshMarkers`, `TetMeshWriter`).

```bash
g3cli tetmesh part.stl part.msh                              # Gmsh 4.1 (--format msh22 for Gmsh 2.2)
g3cli tetmesh part.stl part.mesh --relative-alpha 80 --deviation
g3cli tetmesh part.stl part.msh --curvature-sizing-factor 0.15 --boundary-follows-size
g3cli tetmesh part.stl part.msh --target-tet-count 10000
g3cli tetmesh part.stl part.msh --final-min-dihedral 15       # better angles: no tet below 15 degrees on most inputs
g3cli tetmesh part.stl part.msh --max-volume-error 0.02       # finer wraps until the volume is right within 2 %, or an error
```

- **Method (`--method auto`, the default):** a closed input without size or wrap options is meshed without a wrap, within 0.1 % of its diagonal; all others, and one where that is refused, with the alpha wrap. `--method wrap` always uses the wrap, whose tets enclose the input. The result says `method` (`without_wrap` or `wrap`), `without_wrap_refusal` (why the wrap was used although the options allowed the other way) and `small_parts_kept` (`false`, with a warning: parts or hollow spaces below 1 % of the diagonal were lost, added or joined). Without the wrap `wrap_status` is `null` and `used_alpha` is 0.
- **Scripts that rely on the wrap** need `--method wrap`: an option given with its default value, eg `--relative-alpha 40`, does not count as given.
- **Formats (writers only):** Medit `.mesh`, Gmsh `.msh`, legacy ASCII VTK `.vtk`.
- **Enclosed cavities (#2081):** Without the wrap they stay empty. With the wrap an input with a closed inward shell inside an outward one (a hollow solid) returns `operation_failed` with `tet_status: "cavity_input"` (no `wrap_status`: the wrap did not run); the message names the cavity and its encloser. No file is written. `--fill-enclosed-cavities` meshes it as before, the cavity filled.
- **Options:** `--method`, `--relative-alpha`, `--relative-offset`, `--min-dihedral` (default `10`), `--final-min-dihedral` (default `0` = off), `--max-radius-edge` (default `2`), `--max-circumradius`, `--target-edge-length`, `--grading-factor`, `--curvature-sizing-factor` (default `0` = off), `--target-tet-count` (default `0` = off), `--boundary-follows-size` (default `false`), `--max-steiner-points`, `--no-improve`, `--no-markers`, `--deviation`.
- **Fidelity:** by default the volume has to be within 5 % of the input's, with the same through holes and parts, and the surfaces at most 2 % of the diagonal apart: up to three finer wraps are tried (the third for thin walls), and if none is, the best one is written with `tet_status: "input_not_followed"` and a warning. With `--max-volume-error` or `--max-surface-distance` (`0.02` = 2 % of the diagonal) given the command fails instead and writes nothing. `--max-volume-error 0` turns all these checks off, `--max-surface-distance 0` the last one (and does not count as given).
- **`fidelity` values:** `volume_drift` (against the signed volume; `0.41` is 41 % more, `null` for an open input), `volume_error` (also for open and overlapping inputs), `surface_distance` (at the vertices), `whole_surface_distance` (between them too), `topology` (`same`, `different`, `not_comparable`), `solid_topology` (the same for an input whose faces cross, with `shape_note`: what differs, or why it could not be checked) and the largest vertex distances both ways. A distance above 2 % of the diagonal, another number of through holes, parts or hollow spaces are warnings.
- **Markers & targets:** Boundary triangle refs store `marker + 1` (nearest input group ID or triangle ID) and tet refs store `region + 1` (`0` = unmarked). `targets` reports `min_dihedral_met` and `radius_edge_met` as measured facts; if a target is missed (`targets.met` false) `warnings` says how many tets and how bad (exit code unchanged).

| Size-control flag (all off by default) | Library property | Notes |
|---|---|---|
| `--curvature-sizing-factor <f>` | `CurvatureSizingFactor` | `[0, 100]`; refines by `f / k_max`, graded into interior, clamped by `0.25 * alpha`. |
| `--target-tet-count <n>` | `TargetTetCount` | `0..10000000`; volume-based `h` / `alpha` estimate with at most one retry outside `[0.5x, 2x]`. |
| `--boundary-follows-size` | `BoundaryFollowsSize` | Re-wraps boundary to follow `--target-edge-length` or `--curvature-sizing-factor` (~2–4× time on small/curvature meshes). |

---

## `uv` & `convert`

```bash
# UV atlas (OBJ, PLY, glTF/GLB, g3mesh preserve UVs)
g3cli uv part.stl part_uv.obj
g3cli uv part.stl part_uv.glb --method charts --max-area-distortion 0.1 --max-charts 64

# Format conversion (by file extension)
g3cli convert part.3mf part.glb
g3cli convert part.obj part.stl --binary=false
```

`uv` reports `atlas_status` (`distortion_limit_exceeded` if `--max-charts` was exhausted; layout remains overlap-free; at the default 1024 such a run can be tried again with 4096, and `chart_limit` is the limit used), and `achieved_padding`, the gap kept between the charts and to the border: when the packer finds no layout with `--padding` (many charts, or a padding near 0.25), it lowers the gap, `padding_lowered` is true and a warning says so.

`convert` preserves vertex normals, colors, UVs, and triangle groups whenever the target format supports them (`obj`, `ply`, `gltf`/`glb`, `g3mesh` for vertex attributes; `obj` and `g3mesh` for triangle groups), and emits a warning in `warnings` when the target format omits attributes present on the input mesh. An attribute that only some parts of a file have, or that has values that are not finite, is left out with a warning; corners of an OBJ file that name no normal or UV where others do, and primitives of one glTF mesh that lack an attribute, get a default, with a warning.

---

## `solid_boolean` & `solid_boolean_diagnose`

Wraps `SolidBooleanPipeline` (`mesh_ops/SolidBooleanPipeline.cs`) with exact classification, `SafeRounding`, optional verification (`none`, `no_invented_surface`, `rounding_volume`, `exact_quantities`, `topology_preservation`, `input_intent_guard`, `standard`, or comma-separated combinations), optional `BatchUnion` (`off`, `auto`, `force_batched`), optional `SheetExtension` (`off`, `stated_sheets`), optional reduction, and strongly-typed `remediations[]` on every refusal or actionable warning.

```bash
# Fast read-only O(V+T) pre-flight check (no boolean, no output file)
g3cli solid_boolean_diagnose a.obj b.obj --op difference
g3cli solid_boolean a.obj b.obj --op difference --diagnose-only

# Verified solid boolean with strict_agent policy
g3cli solid_boolean a.obj b.obj out.obj --op difference \
  --verification standard,input_intent_guard --policy strict_agent

# Cut with an open sheet and extend short rims up to 5% of diagonal
g3cli solid_boolean workpiece.obj sheet.obj cut.obj --op difference \
  --input-roles solid,sheet --sheet-extension stated_sheets
```

- **Default policies:** `--policy default` on CLI; `--policy strict_agent` by default over MCP (`g3cli mcp`). Under `strict_agent`, `solid_boolean` refuses before writing `output` with `code: "policy_refused"` (exit `1`, MCP `isError: true`) and structured `remediations[]` whenever `result_kind` is `empty_after_rounding` or `solid_not_clean`, `thin_components_kept > 0`, or `inputs_with_winding_outside_zero_one` is non-empty. Two other result kinds are accepted on purpose: exact empty results (`empty_exact`, eg disjoint inputs of an intersection: the right answer) and `solid_with_contacts` (the exact result, valid, whose only defects are contacts where solids touch at points or along edges; `report.only_contacts` is `true`).
- **`diagnose_only`:** `solid_boolean --diagnose-only` runs `Diagnose()` like `solid_boolean_diagnose`; it refuses `output` and `policy` with `invalid_arguments` (it writes no file and applies no policy). The verification and reduction parameters are not used by `Diagnose()`.
- **`report.repaired_inputs`:** one entry for each input that `input_repair` closed. `unclear_shells_filled` counts inner shells that run the same way as the solid around them, `hollow_spaces_put_back` says that a filled hollow space was restored, and `unclear_hollow_spaces` counts filled components that may be hollow spaces. `walls_across_bodies` counts walls in several bodies together, `walls_under_a_hole` closed walls under a hole of the surface around them, hollow spaces or bodies inside out, `hollow_spaces_doubtful` hollow spaces that the input does not clearly have. All but `unclear_hollow_spaces` and `hollow_spaces_doubtful` come from the robust repair only.
  - `result_losses`, `lost_surface_share`, `lost_open_surface_share`, `thickened_surface_share`, `wrap_missing_volume_share` and `divided_space_share` say what the robust repair knows that it lost of the input, as in the answer of `repair`. Each loss is also named in `warnings`. It is a hint about the repaired copy: the result can be right all the same.
- **`report.inputs_with_filled_hollows`** lists inputs with a hollow space that is filled only because the solid around it is stored more often than its walls; `report.repair_volume_not_confirmed` is `true` then.
- **`doubled_parts`** (`read_one_side` by default, `report`, `refuse`): what to do with solids stored with both sides of every triangle, which cancel to nothing in a boolean. `report.doubled_inputs` lists them (`parts`, `open_parts`, `nested_parts`, `unclear_sides`, `triangles`, `volume`, `read_one_side`). Look at the result where `report.repair_volume_not_confirmed` is `true`: which side faces out was a guess there.
- **`input_roles`:** a list in input order (`a`, `b`, then `more`), separated by `,` or `;`; every entry is `solid` or `sheet` (an empty entry such as `solid,,sheet` is `invalid_arguments`). Only trailing entries can be omitted: inputs after the last entry stay unstated, and a Difference auto-routes an open unstated tool (tried as a sheet first).
- **Typed `remediations[]`:** Each entry carries `action_id`, `risk` (`geometry_preserving`, `bounded_geometry_change`, `intent_dependent`, `inspect_only`), `requires_intent_confirmation`, `target_input`, `parameter_delta` (the new values of `solid_boolean` CLI/MCP parameters, typed; only keys of the `solid_boolean` input schema), `assumption`, `metrics`, and optional 3D `witness_point`. A library key without a CLI parameter (none today) goes to `unmapped_parameter_delta` instead. The values are full values for the call that was made: `automatic_steps` OR-s the new flags into the call's flags, `max_pieces` doubles the call's budget, and `input_roles` keeps the call's stated roles.
- **`input_roles` deltas are not 1-to-1 with 3+ inputs:** `input_roles` has no "unstated" entry, so a delta that states the role of input `k` must state every input before `k`; positions the call left unstated are filled with `solid` (what an unstated closed input is). An open tool that a Difference auto-routed at such a position would then be refused as open: restate it as `sheet` before applying the delta.
- **Timeout:** `--timeout-ms <ms>` (`0` = no limit) wires a `CancellationTokenSource` to `SolidBooleanPipeline.Cancellation`, which the pipeline polls during the boolean and the reduction; expiry returns `code: "cancelled"` (exit `5`) without writing `output`. When the pipeline itself observed the cancellation, the payload carries `pipeline_status: "cancelled"` with the report (and, for `solid_boolean_diagnose`, `input_diagnostics`). Over MCP the server's `--timeout-ms` caps the call (the shorter limit wins).

---

## `sheet_extend` & `sheet_extend_diagnose`

Wraps `MeshSheetExtension` (`mesh_ops/MeshSheetExtension.cs`) to diagnose or extend the free rim of an open cutting sheet that stops just short of a closed workpiece's surface. **Experimental:** it often refuses on real sheets, and an accepted extension can miss a curved surface ([measured limits](../../../docs/guides/booleans-cutting.md#a-sheet-that-ends-short-of-the-surface)).

```bash
# Read-only rim diagnosis (runs[], max_depth_relative, u_relative_to_workpiece)
g3cli sheet_extend_diagnose sheet.obj workpiece.obj

# Build and verify extended sheet
g3cli sheet_extend sheet.obj workpiece.obj extended_sheet.obj --max-extension 0.05
```

- **Timeout:** `timeout_ms` is checked between steps only (after each file read, before and after the extension, before the write); it does not stop a running extension, because `MeshSheetExtension` takes no cancellation token.
- **Key outputs:** `extension_status`, `diagnosed`, `extended`, `max_depth_relative`, `u_relative_to_workpiece`, `witness_point`, `runs[]`, `report`, and `frame_limit_note`.
- **Known frame-dependence limit (`#1704`):** `MeshSheetExtension` measures `max_extension` against the sheet's bounding-box diagonal and subdivides outer strip edges in the input coordinate frame, so boundary cases near the depth limit or an exit-wall obstacle (`depth_above_limit`, `outer_edge_inside`, `inverted_quad`) can depend on orientation; no accepted cut is wrong. Refusals for those statuses include this note in `message` and `frame_limit_note`.

---

## `convex_decomp`

Wraps `MeshConvexDecomposition` (`mesh_ops/MeshConvexDecomposition.cs`) to decompose a clean, closed, self-intersection-free solid into strictly convex collision hulls and matching watertight solid cut parts.

```bash
g3cli convex_decomp part.obj --output-dir out_hulls --concavity 0.02
g3cli convex_decomp part.obj --output-dir out_hulls --strategy greedy --plane-mode world_axes --max-vertices 32
```

- **Clean solids only:** Non-clean inputs fail with `operation_failed` (`decomp_status: "NotCleanInput"`) without auto-repair; run `g3cli repair` explicitly first.
- **Budget refusal:** When `--max-hulls` or `--max-depth` prevents reaching the target concavity, the command fails with `operation_failed` (`decomp_status: "BudgetExceeded"`) and writes no files, while still returning the summary fields in the error JSON.
- **Key outputs:** `decomp_status`, `hull_count`, `reference_scale`, `max_concavity`, `all_parts_clean`, `all_hulls_convex_and_clean`, `used_overlap_fallback` (the hulls may overlap), `input_volume`, `total_part_volume`, `total_hull_volume`, and `pieces[]` (`index`, `hull_vertices`, `hull_triangles`, `hull_volume`, `part_volume`, `concavity`, `relative_concavity`, `certified`, `depth`, plus `hull_file`/`part_file` when `--output-dir` is given).
- **Options:** `--concavity` (`0.05`), `--abs-concavity` (`0`), `--max-hulls` (`64`), `--max-depth` (`16`), `--max-vertices` (`0` or `>= 4`), `--strategy` (`mcts` | `greedy`), `--plane-mode` (`auto` | `pca_axes` | `world_axes`), `--certify`, `--merge`, `--prevent-overlap`, `--overlap-fallback` (`true`: if the hulls cannot be kept apart, decompose again with overlap allowed), `--emit-parts`, `--format` (`obj`), `--binary`, `--max-threads` (`0`), `--timeout-ms` (`0`).

---

## `mitered_offset`

Feature-preserving exact mitered offset or open-sheet thickening via `gs.MeshMiteredOffset`.

```bash
g3cli mitered_offset part.stl part_offset.stl --distance 1.0 --mode outward --miter-limit 4.0
g3cli mitered_offset sheet.obj thick.stl --distance 0.5 --mode double_sided
```

- **Flags:** `input`, `output`, `--distance` (required, finite `> 0`; half-thickness in `double_sided`), `--mode` (`outward` default, `inward`, `double_sided`), `--miter-limit` (default `4.0`, in `[1, 1e4]`), `--safe-rounding` (default `true`), `--max-pieces` (default `0`, unlimited), `--self-intersections`, `--binary`.
- **JSON fields:** `input`, `output`, `mode`, `distance`, `miter_limit`, `offset_status`, `polyhedra_count`, `contacts`, `rounding_clean`, `input_mesh`, `mesh`, `warnings`.
- **Errors:** returns `empty_mesh` (with `offset_status` and `polyhedra_count`) when an inward offset consumes the entire solid; `cancelled` on cancellation; `operation_failed` for other non-success statuses.

---

## `plane_cut`

Cuts a mesh by a plane (`origin`, `normal`), removing the positive half-space and optionally capping planar cut loops (`g3.MeshPlaneCut`).

```bash
g3cli plane_cut box.stl half.stl --origin 0,0,0 --normal 1,0,0 --fill-holes
```

- **Flags:** `input`, `output`, `--origin 'x,y,z'` (required), `--normal 'x,y,z'` (required, non-zero), `--fill-holes` (default `true`), `--collapse-degenerate` (default `true`), `--self-intersections`, `--binary`.
- **JSON fields:** `input`, `output`, `origin`, `normal`, `cut_loops`, `cut_loops_failed`, `holes_filled`, `exact_cut`, `mesh`, `warnings`. If `FillHoles` does not close all loops, or a cap is degenerate or crosses the mesh, `holes_filled` is `false` and a warning is emitted.
- **Closed input, `--fill-holes`:** if a cap or the capped half is not clean, it is cut again with `gs.SolidPlaneCut`. `exact_cut` is `true` if that needed the exact boolean; the result then has no vertex normals, colors or UVs (a warning says so), `--collapse-degenerate` does not apply to the second cut, and an empty half gives `empty_mesh`. `cut_loops` and `cut_loops_failed` describe the first cut. If the exact cut refuses, the first result is written with a warning that names the defect.
- **Errors:** returns `empty_mesh` if the cut removes all triangles, or `operation_failed` if `Cut()` fails.

---

## `partition`

Exact multi-material conformal partition of two or more closed solids in a single exact arrangement (`g3.ExactMeshPartition`).

```bash
g3cli partition "a.stl,b.stl" --output-dir out_mats --output-ext obj --rule lowest_index_wins
```

- **Flags:** `inputs` (required, comma-separated paths, at least 2), `--output-dir` (optional; created if absent, writes `mat_<id>.<ext>`), `--output-ext` (default `obj`: `obj`, `stl`, `ply`, `off`, `3mf`, `gltf`, `glb`, `g3mesh`), `--walls-output` (optional `.ply`: all materials in one file, each wall once, with the face properties `material_back` and `material_front`, see [File Formats](../../../docs/guides/file-formats.md#several-materials-in-one-file-materialcomplexio)), `--rule` (`lowest_index_wins` default or `exact_occupancy_mask`), `--strict-rounding` (default `true`), `--binary`.
- **JSON fields:** `input_count`, `rule`, `partition_status`, `rounding_clean`, `material_count`, `materials[]` (`material_id`, `triangles`, `vertices`, `volume` as `{min, max}` around the exact volume before the rounding, optional `output`), `interfaces[]` (each wall between two materials once: `material_id`, `other_id` with 0 for the outside, `area` after the rounding, `triangles`), `walls_output` (only with the flag), `warnings`.
- **Errors:** returns `operation_failed` with `partition_status` on library failure, and `invalid_arguments` if `--walls-output` has the name of a material's file in `--output-dir`.

---

## `tolerance_boolean`

Certified 3-valued tolerance-band boolean (`g3.ToleranceBandBoolean`) on two nominal closed solids expanded by `±tolerance`.

```bash
g3cli tolerance_boolean a.stl b.stl --op difference --tolerance 0.05 --certain-output cert.stl --possible-output poss.stl
```

- **Flags:** `input_a`, `input_b`, `--op` (`difference` default, `union`, `intersection`), `--tolerance` (required, finite `> 0`), `--certain-output`, `--possible-output`, `--strict-rounding` (default `true`), `--binary`.
- **JSON fields:** `op`, `tolerance`, `tolerance_status`, `certain_volume`, `uncertain_volume`, `possible_volume`, `volume_interval` (each `{min, max}`), optional `certain_output`, `certain_empty`, `possible_output`, `possible_empty`, `warnings`.
- **Errors:** returns `write_error` upfront if an output directory does not exist, or `operation_failed` with `tolerance_status` on library failure.

---

## `remesh_quality`

Runs the worst-first triangle quality post-pass (`gs.RemeshQualityPass`) certified within a deviation band of the input or optional `--reference` mesh.

```bash
g3cli remesh_quality input.stl improved.stl --relative-deviation 0.005 --crease-angle 30
```

- **Flags:** `input`, `output`, `--reference` (optional reference mesh; defaults to input), `--relative-deviation` (default `0.005`, fraction of reference diagonal, in `(0, 1]`), `--crease-angle` (default `30.0`, in `[0, 180]`), `--self-intersections`, `--binary`.
- **JSON fields:** `input`, `output`, `quality_status`, `min_angle_before`, `min_angle_after`, `within_band`, `max_deviation`, `mesh`, `warnings` (includes warnings when `quality_status` is `unchanged` or `within_band` is `false`).
- **Errors:** returns `operation_failed` with `quality_status` when the status is neither `improved` nor `unchanged`.

---

## `deform`

Handle-based mesh deformation using ARAP (`ArapMeshDeformer`, default) or biharmonic (`BiharmonicMeshDeformer`).

```bash
g3cli deform mesh.obj out.obj --method arap --handles '[{"vertex":0,"position":[1,0,0]},{"vertex":1,"position":[0,1,0]}]'
```

- **Flags:** `input`, `output`, `--handles` (required JSON array of `{"vertex": id, "position": [x, y, z]}`), `--method` (`arap` default or `biharmonic`), `--max-iterations` (default `200`, ARAP only; in `1..10000`), `--self-intersections`, `--binary`.
- **JSON fields:** `input`, `output`, `method`, `handle_count`, `deform_status`, `converged`, `iterations`, `residual`, `mesh`, `warnings`.
- **Errors:** returns `invalid_arguments` on malformed handle JSON or missing vertices, or `operation_failed` with `deform_status` on solver failure.

---

## `smooth`

Iterative surface smoothing (`g3.MeshIterativeSmooth`) with uniform, cotangent, or mean-value weights.

```bash
g3cli smooth mesh.obj smooth.obj --iterations 10 --alpha 0.25 --type cotan --keep-boundary
```

- **Flags:** `input`, `output`, `--iterations` (default `10`, in `1..500`), `--alpha` (default `0.25`, in `(0, 1]`), `--type` (`uniform` default, `cotan`, `mean_value`), `--keep-boundary` (default `true`), `--self-intersections`, `--binary`.
- **JSON fields:** `input`, `output`, `type`, `iterations`, `alpha`, `smoothed_vertices`, `mesh`, `warnings`.
- **Errors:** returns `operation_failed` if no free interior vertices remain or smoothing fails.

