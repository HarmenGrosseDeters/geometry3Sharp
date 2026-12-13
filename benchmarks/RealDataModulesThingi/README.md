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
| `slice2d` | two parallel planar sections of the model (loops of `MeshIsoCurves`, even-odd): Clipper2 union / intersection / xor / difference with the area identities (inclusion-exclusion, xor, difference), offset in and out monotone, determinism; `ConstrainedDelaunayMesh2` of the segments of both sections (they cross), without and with `SnapTolerance` = diagonal x 1e-6: Success, one triangle orientation, every constraint piece is an edge, local Delaunay of every other edge (error-bounded incircle), determinism |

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
