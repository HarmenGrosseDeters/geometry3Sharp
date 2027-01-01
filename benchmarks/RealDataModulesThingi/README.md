# RealDataModulesThingi

Geodesic distances, ARAP, biharmonic deformation, hole filling and TPMS lattices were tested on procedural shapes only. This benchmark runs them on the clean
closed Thingi10K models (`benchmarks/BooleanComparison/thingi-pairs/clean_models.csv`: 3236 models, closed, manifold, no self-intersections) with oracles that
need no external tool. Nothing of the data is committed; the models are fetched at run time into a directory outside the repository, and the rows hold ids, sizes,
verdicts, ratios and defect classes, never a mesh or a coordinate. Every row is also printed to the job log as `row| <json>`; `summary` reads rows files and saved job logs.

One process is one case (model x module) and prints one JSON row. A violated oracle is a defect class (`defects`: class -> worst value); the summary counts the classes
per module with their rates and the worst cases. Verdicts: `ok`, `defects`, `refused` (the library says no with a status: counted, not a defect), `exception`,
`load-failed`, `timeout`, `process failed`.

| module | oracles |
|---|---|
| `geodesic` | seeded source: every distance at least the straight line distance and at most the Dijkstra distance along the edges (heat method with its documented band of 2 % + half a mean edge, `PolyhedralGeodesicDistance` with a rounding band); zero at the source, finite exactly on the source's component; `PolyhedralGeodesicDistance` symmetry s -> t against t -> s; heat against polyhedral distance (share outside the documented band); both deterministic (second run, same bits). `ExactMeshGeodesicDistance` (internal, visible to this project; models up to 20000 triangles, 3M windows): lower <= upper, lower between the straight line and Dijkstra, the polyhedral distance inside the enclosure, symmetry (the enclosures of s -> t and t -> s meet); relative width reported |
| `arap` | 6 handles per part by farthest point sampling: a rigid motion of all handles must give the rigid motion of the mesh (energy 0); a translation likewise; a bend (half the handles stay, half move by 10 % of the diagonal): handles exact, finite, degenerate and flipped triangles, determinism, energy of the converged result at most the energy after one iteration, `Prepare` + `Solve` equal to `Compute` |
| `biharmonic` | translation of all handles reproduced; the bend case as for ARAP (no energy field) |
| `holefill` | holes of 20, 200 and 2000 triangles punched by a breadth first search over the triangle adjacency (one boundary loop only); `MinimalHoleFill`, `SmoothedHoleFill`, `LiepaHoleFill`, `BiharmonicHoleFill`, `AutoHoleFill` on a copy: an accepted fill is closed and `NotCleanReason` empty, its area is at most 4 x the removed area, sampled patch -> original and removed original -> patch distances over the hole diameter at most 0.5 (a filler that declines is counted in `*_declined`, not a defect) |
| `tpms` | the model is the `DomainMesh` of a gyroid sheet (30 %) and a Schwarz D skeletal lattice (40 %), cell size diagonal / 6, 12 cubes per cell: status `Ok` (`NotResolved` / `TooLarge` are refusals) and a result that passes `NotCleanReason`, sampled vertices inside the domain (at most a quarter cube outside), mesh volume over domain volume equal to `RealizedVolumeFraction`, a second `Compute` and a fresh instance give the same bits; the realized fraction over the target is reported |
| `remesh` | second set (`Program.Extra.cs`): `Remesher` with the CLI recipe (projection onto the input, creases 30 degrees, smoothing 0.5, 10 passes) at max(mean edge, diagonal / 120), three modes (guard off = the library default, guard on, and `GuardedRemesh.Run`: the guard only for a result with a crossing, option C of #2664), at two target lengths, and a third refinement target (diag / 150) where the input is coarser: closed, manifold, oriented, no self-intersections (`NotCleanReason`), finite, topology unchanged, certified-bound Hausdorff distance to the input at most half the target edge (untuned; ratio in the row), `GuardedRemesh` twice on a quarter of the models (same bits, time spread) |
| `contour` | `MeshWindingNumberSolidify` at resolution 64, plain and adaptive with the topology certificate: `NotCleanReason`, volume IoU at least `MinVolumeIoU`, a certified result has the input's topology, a second run gives the same bits; topology changes of uncertified results are reported as a rate |
| `repair` | scanned-sets workflow (`Program.Scanned.cs`): `MeshRobustRepair` with its defaults on inputs that are not clean. Verdict `refused` where `Apply()` is false (with `ResultReason`), defect classes `apply_true_not_clean` (a silent success), `apply_over_20s` (CLAUDE.md: a potential defect) and `result_empty`; the row also has the input's defect flags, the path, `UsedInput`, the phases and the result volume |
| `slice2d` | two parallel planar sections of the model (loops of `MeshIsoCurves`, even-odd): Clipper2 union / intersection / xor / difference with the area identities (inclusion-exclusion, xor, difference), offset in and out monotone, determinism; `ConstrainedDelaunayMesh2` of the segments of both sections (they cross), without and with `SnapTolerance` = diagonal x 1e-6: Success, one triangle orientation, every constraint piece is an edge, local Delaunay of every other edge (error-bounded incircle), determinism |
| `convex` | `MeshConvexDecomposition` with defaults (#3130): status, time, phase times, a hash of all pieces to compare two refs, `> 20 s` flag; a success is judged from the meshes alone (hulls closed and convex, parts inside and filling the solid, no overlap, distance within the threshold), hulls below `1e-7` of the volume are counted (`tiny_hulls`), and the judge must find five planted errors (`convex_judge_misses_*` is a fault of the judge); canary `canary-lbracket` |
| `reduce_parts` | models of several parts simplified with `Reducer.PreventSelfIntersections` and `PartitionedReducer`, without and with the check for parts that a collapse jumps over (#3698): `wrong_old`, `wrong_new` (parts on another side than before), `changed` (right without the check, other with it), `time_factor` |
| `exact2d` | runs `benchmarks/RealData2DBenchmark` on the model (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2Polygons`, `SnapRounding2` against its own exact oracles) after that benchmark's `canary` and `selftest`; verdict `defects` (oracle, exception, scale, canary), `timeout` (also a spent budget), `refused` or `ok` |
| `sweep` | `ExactMeshSweptVolume` (#3083) along a seeded 3-segment U-turn (0.25 x diag) plus up to 5 self-touching variants (`touch-cbridge-vert`, `touch-twin-extrude`, `touch-cbridge-aabb`, `touch-twin-aabb-slide`, its generic-direction control `touch-twin-aabb-generic`, with boolean phase times in `phases`; emitted as their own rows; `summary` reports `contacts > 0` separately) and procedural `canary-cube` / `lignite-bucket-wheel`: `NotCleanReason` (zero crossings), volume monotonicity, point oracle, determinism, `> 20 s` flag |
| `sheets` | `MeshSheetQuery2d` (#3981): 2000 plan queries judged in exact fractions by [SheetQueryCheck](../SheetQueryCheck/README.md), 2^k scaling bit for bit, build and query time against the expected time; canary `canary-sheets`. `sheets <data folder>` runs every mesh and elevation window of a folder ([SheetQueryCheck](../SheetQueryCheck/README.md)) |

The thresholds are the documented accuracy of each module, not pass criteria of the benchmark; a defect class with many cases and a small value is a report of the documented band being wrong or too tight, not necessarily a bug.
Each module also has a triangle cap (`MODULE_CAP` in `thingi_modules.py`) below the workflow's `max_tris` (default 60000).

```
dotnet build benchmarks/RealDataModulesThingi/RealDataModulesThingi.csproj -c Release
S=benchmarks/RealDataModulesThingi/thingi_modules.py
python3 $S plan cases.jsonl --modules geodesic,arap --count 50 --shard 0 --shards 4       # count 0 = all models up to --max-tris
python3 $S fetch ~/thingi-data cases.jsonl
python3 $S run cases.jsonl ~/thingi-data rows.jsonl --timeout 300 --budget 60
python3 $S summary rows.jsonl
python3 benchmarks/RealDataModulesThingi/test_thingi_modules.py
```

Workflow: `.github/workflows/real-data-modules-thingi.yml` (manual, GitHub-hosted runners; inputs `ref`, `modules`, `count`, `shards`, `max_tris`, `ids`, `timeout_s`, `budget_s`). A new workflow can be dispatched only once it is on master.

## Module alphawrap_frame (issue #2751 item 11)

Question: does `MeshAlphaWrap` lose accuracy when the model sits far from the origin (UTM-like offset)? P is the model scaled to diagonal about 100 and placed at an offset of (350000, 5650000, 350); C is the same model in an exact local frame (P minus a multiple of 1024); C2 is a second exact local frame (control). P, C and C2 are wrapped with `CenterInput = false` (the baseline, see below), the shipped path with the library defaults; C is wrapped twice as a determinism canary.

Criterion: `frame_loss` when hd(P,C) / max(hd(C,C2), ulp) > 2. hd is a vertex-sampled symmetric distance (DMeshAABBTree3), a lower bound of the Hausdorff distance. The control measures the wrap's own translation dependence; only distance beyond it counts as loss from the global frame. `hd_gt_8ulp` is a row field only (not a defect). Other defects: `status_differs`, `clean_differs`, `canary_not_deterministic`, `control_failed` (C2 fails or differs in status from C), `result_null` (success without a result). The baselines P, C, C2 and the sweeps wrap with `CenterInput = false`; the shipped path (library default `CenterInput = true`) is measured on the same P and C: fields `lib_status_*`, `lib_same_bits`, `hd_lib_ulps` (expected 0 or about one ulp of a coordinate at a few vertices; owner 2026-12-17: the shipped path is identical up to one ulp, not bit for bit. Cause: where C has a lattice shift of its own, the C side is moved back by two roundings and P by one, which differ at ties, #2965), `hd_lib_vs_off_p_ulps` / `hd_lib_vs_off_c_ulps` (information); when the two results are not bit-identical, `lib_diff_kind` (`zero_sign`: only the sign of a zero differs, `order`: the same positions in another vertex order, `positions`: another position set, `count`: another vertex count), `lib_diff_vertices` and `lib_diff_max_ulps`; defects `lib_status_differs`, `lib_frame_loss` (value hd_lib_ulps; only when the two results differ by more than 1 ulp at the offset magnitude, a one-ulp difference is information).

Separating probes: an offset sweep `sweep_e{m|p}N_*` (exact shifts 2^e, e = -12..6 step 2, result compared in the global frame) and a 1-ulp perturbation control `perturb_*` (one seeded vertex x moved by BitIncrement).

Exact-shift sweep `ex_*`: the model is first snapped to a grid of 2^-28, so every shift 2^e (e from -12 to 6) and the offset T are exact translations (checked per vertex, defect `ex_shift_not_exact`). The older `sweep_*` fields add 2^e in doubles, which rounds finer coordinates, so they mix shift size with input rounding; read the `ex_*` fields for the translation dependence. `ex_utm_hd_over_alpha` is the distance between the wrap of the snapped model and of the same model shifted by T, in units of alpha.

`ctr_hd_over_alpha`: prototype of an internal centering. G and G + T are each moved by the multiple of a power-of-two lattice (at least the diagonal) nearest to their bounding box centre before the wrap and back after; both wraps then see the same bits, so the distance must be 0 for every model (`ctr_tris_equal` true). A value above 0 refutes centering as the fix.

Weak points: the sampled distance is a lower bound; frame dependence without precision loss is caught only through the control; a large control distance masks real loss. `ALPHAFRAME_OFFSET_SCALE` (0 = canary, offset 0) is a local-only environment variable (the workflow cannot set it). `budget_s` is unused here; the process timeout covers the module.

## Module wraphollow (issue #4708)

Question: how often does a finer alpha turn a wrap that is filled at 1/20 of the diagonal (the default until #4708) into a hollow shell, and how wide is the opening? Wraps at 1/20, 1/30, 1/50, 1/70, 1/100 and
1/100 with `MeshAlphaWrap.SkipNearFacets`; fields, judge and self-check are in the head of `Program.WrapHollow.cs`. Through `real-data-web-sample.yml` with `modules=wraphollow`.

Weak points: "surrounded" (at least 90 % of 64 directions hit the model) leaves out rooms with one open side; those show in `emptied_<n>` only, together with filled hulls around open sheets.

## Scanned sets: Objaverse and Google Scanned Objects (issue #2729)

`scanned_sets.py` plans and fetches two other sets for the same driver (`run` and the rows are those of `thingi_modules.py`): Objaverse (only objects whose metadata licence is `by` or `cc0`, seeded order, glb files; by default from `objaverse_all_shards.csv`, a random list of 6,000 objects over all 160 metadata shards, written by `draw_web_list.py`; a sample cannot be larger than what the face filters leave of it, about 3,200 at 1,000 to 50,000 faces) and the Google Scanned Objects (CC-BY 4.0, the primary source Gazebo Fuel, `meshes/model.obj` of each zip; `G3_WELD=1` joins the open texture seams of the OBJ files before the module runs). Nothing is committed or uploaded: the data directory must be outside the repository. Every plan has the canary `canary-boxes` (two overlapping unit boxes, union volume 1.5); `summary` exits with 2 when it is wrong, and it prints the share of refused or failed cases with the 95 % Wilson interval.

```
S=benchmarks/RealDataModulesThingi/scanned_sets.py
python3 -I $S plan cases.jsonl --dataset objaverse --count 400 --meta-shard all --max-faces 50000 --shard 0 --shards 32
python3 -I $S fetch ~/scanned-data cases.jsonl
python3 -I benchmarks/RealDataModulesThingi/thingi_modules.py run cases.jsonl ~/scanned-data rows.jsonl --timeout 300 --budget 60
python3 -I $S summary rows.jsonl
python3 benchmarks/RealDataModulesThingi/test_scanned_sets.py
```

A sample from all shards on runners: `.github/workflows/real-data-web-sample.yml` (manual only). `objaverse_all_shards.csv` also holds some models that development has seen (shards 000-000 and 000-077): a held-out sample has to leave them out. Pairs of `end_to_end.py` depend on the length of the list, so record the ref.

Workflow: `.github/workflows/real-data-scanned-sets.yml` (manual, GitHub-hosted; inputs `ref`, `dataset`, `modules`, `count`, `meta_shard`, `max_faces`, `shards`, `timeout_s`, `budget_s`). The Fuel download works on the runners (the listing ends with a 404 past the last page).

Weekly run (owner OK 2026-12-15): `real-data-scanned-sets.yml` also runs on a schedule (Sunday 03:00 UTC) with the defaults `dataset` objaverse, `modules` repair, `count` 400, `meta_shard` all, `max_faces` 50000, `shards` 32 on the master commit; GSO stays manual. The sample is the same seeded 400 objects every week, the canary is required, and the report ends with `scanned_sets.py compare`: the failure-like rows, refusals, `apply_true_not_clean` and the cases over 20 s of this run against the previous successful scheduled run, and the cases that became or stopped being failure-like. 

**New baseline from 2026-12-27.** The weekly sample is drawn from all 160 metadata shards (the first 400 usable rows of `objaverse_all_shards.csv`). **Do not compare its numbers with earlier weeks:** up to 2026-12-20 the sample was 400 objects of shard 000-000 alone (first run, #2729, run 49148805990: 18 % failure-like, of which 4.5 % refused, mostly `open part lost`, and 13.8 % over 20 s). The first run of the new sample has no earlier cases to compare with. The old sample by hand: dispatch the workflow with `meta_shard` 000-000, `count` 400, `shards` 32 and the wanted `ref` (`question` and `full_reason` filled in).
