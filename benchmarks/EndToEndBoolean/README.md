# EndToEndBoolean

How often does the whole way from a file to a boolean result work on real models as they are, including the defective ones? The other real-data runs
start from filtered clean models (`BooleanComparison`, `thingi-pairs`) or stop after the repair (`RepairFidelityThingi`).

- **Models:** pairs drawn at random from all Thingi10K files up to 200k triangles (`end_to_end.py plan`, seed 20261222); no filter on quality. Each pair
  is scaled to a longest side of 1 and placed in three poses: `random` (rotated), `flush` (lowest points in one plane, exactly coplanar where both have
  a flat bottom) and `near` (as `flush`, tilted by 1e-7 rad). Union, intersection and difference each.
- **Other sources:** `--source objaverse` (web models, CC-BY and CC0 only) and `--source gso` (Google Scanned Objects), through
  `RealDataModulesThingi/scanned_sets.py`. Every mesh of a file is read, as `StandardMeshReader.ReadMergedMesh` does (#3266), so that older refs of the library can be measured too.
- **Paths:** `exact` (`ExactMeshBoolean` on the file), `pipeline` (`SolidBooleanPipeline` defaults), `pipeline_repair` (the pipeline with
  `AutoRepairThenRobust` and `ByNesting`), `repair` (`MeshRobustRepair` of both, then `ExactMeshBoolean`: the way the guide recommends),
  `repair_raw` (the same with `RawInputReference`); as black boxes
  `manifold` (with its `merge()`), `meshfix_manifold` (MeshFix, then Manifold) and `repair_manifold` (our repair, then Manifold). `E2E_PATHS=repair,pipeline` runs only these, `E2E_POSES=random` only this pose.
- **Judge:** libigl's fast winding number of `A.off` and `B.off` says at 20,000 random points what the two solids are (nonzero rule; a mesh of negative volume is reversed first). The library reads, scales and
  poses the files that the judge gets, so a part that the reader drops would be missing for the judge too; `end_to_end.py import` compares the reader with libigl's
  (for glb files, which libigl does not read, with trimesh, there with node transforms and winding).
- **Not judged:** points where the winding number of a file is not near an integer, or is negative. A pair is judged only if at least 80 % of the points and at least 200 points of A ∪ B are (in every pose); the others have their own column and are never right.
- **Wrong solid:** at least 5 points, and more than 1 % of the solid the operation should give, are on the wrong side, or a vertex lies outside both sample boxes. The summary also counts at 0.5 % and 0.2 %.
- **Validity** (closed, manifold, no self-intersection) is checked with `MeshRobustRepair.NotCleanReasons`, for all tools alike; tiny triangles alone do
  not count against anybody. A solid that only touches itself along an edge or at a vertex, without a crossing, counts as valid; the column "touching itself" counts these.
- **Verdicts:** `right`, `refused`, `flagged` (a bad result that the path itself calls not clean), `silent` (a bad result reported as good), `unmeasured` (an answer without a result file or a check). A row that failed or a file that cannot be read
  is a failure of every path and stays in the denominator. A result that is right by both judges although the path calls it not clean (`RoundingClean` false) counts as `right`; the summary counts these on their own, because a caller who checks the
  flag throws them away.
- **Pairs:** the first table of `summary` counts pairs whose operations are right in every pose, for each path and for "pipeline, then repair" (the pipeline's answer, and the repaired one where it refuses; not a path of the library).
- **Canary:** results planted with a known verdict go through the same code (23 of them, and the counting of the summary). 23 of 23 hand mutants of the judge fail it, among them all of the review of #3265.
- **Older rows** hold no size of the solid of each operation. `E2E_PATHS=truth` computes only that, and `summary old.jsonl truth.jsonl` judges the old rows again; it stops if the truth is not the same.

```
dotnet build -c Release benchmarks/EndToEndBoolean
python3 benchmarks/EndToEndBoolean/end_to_end.py canary      # needs: pip install numpy manifold3d libigl
```

`end_to_end.py trace <id>...` shows for single models what the repair did in five settings and compares its solid with the file by winding number and by ray
parity. Use it on every `silent` row before calling it a defect: for files with inconsistently oriented triangles the winding number itself is meaningless.

Real models are fetched and run only on GitHub-hosted runners (`.github/workflows/end-to-end-boolean.yml`).

Limits: a solid thinner than about 1e-3 of the model is rarely hit by the points; what a defective file means is a convention (the nonzero rule); the
validity check is the library's own.

## Results 2026-12-22 (#1786)

Counted with the judge above. The first counts of the day used an older judge that could call small wrong solids and unjudged pairs right; the rows were judged again (truth run 50990945833, comments 7939901409 and 7940226556 on #1786).
A pair is right when all its operations are. "Not flagged" leaves out the pairs with a result that the path itself calls not clean although neither judge finds a defect.

**3D-print files** (Thingi10K, three poses, 9 operations; runs 50933438804 and 50934148126, 9 multi-part pairs from 50941272613; pairs 240 to 359 from run 50967854445):

| Path | Pairs 0 to 239 (238 judged) | Not flagged | At 0.5 % / 0.2 % | A defective file (162) | Pairs with a silent error | Pairs 240 to 359 (117 judged) |
|---|---|---|---|---|---|---|
| `pipeline`, then `repair` | **235 (98.7 %)** | 232 | 232 / 231 | 159 | 3 | 113 |
| repair on refusal (PR #3268, one call) | not run | | | | | **113 (97 %)** |
| `repair` | 228 (96 %) | 224 | 225 / 224 | 152 | 5 | 111 |
| `pipeline` | 193 (81 %) | 193 | 193 / 193 | 117 | 0 | 87 |

The order "pipeline, then repair" was found on pairs 0 to 119 (117 of 118) and registered before pairs 120 to 239, where it gives 118 of 120. All paths, on 116 of the pairs 0 to 119 (the 4 multi-part pairs were not repeated with the black boxes; 114 judged):

| Path | Right | Both files clean (45) | A defective file (69) | Pairs with a silent error |
|---|---|---|---|---|
| `repair` | 110 | 45 | 65 | 3 |
| `pipeline_repair` | 98 | 45 | 53 | 3 |
| `pipeline` | 98 | 45 | 53 | 0 |
| `repair_manifold` | 96 | 43 | 53 | 18 |
| `exact` | 95 | 44 | 51 | 2 |
| `manifold` | 51 | 43 | 8 | 41 |
| `meshfix_manifold` | 47 | 30 | 17 | 64 |

Manifold documents that its input must not intersect itself, and MeshFix keeps one part of a model by design.

**Web models** (Objaverse, pose `random`, 3 operations):

| Path | Pairs 0 to 99 (55 judged) | Pairs 100 to 199 (49 judged) |
|---|---|---|
| `pipeline`, then `repair` | 38 | 34 |
| repair on refusal (PR #3268) | 34 | 32 |
| `repair` | 37 | 33 |
| `pipeline` | 6 | 7 |

Both samples, "pipeline, then repair": 72 of 104 = 69 % (69 not flagged, 66 at 0.5 %, 63 at 0.2 %). After `repair`, 61 of 312 operations are silently wrong. Most of these files are many thin open parts; `Solidify` loses walls thinner than its grid.

**The repair's own measure** (`ResultVolumeIoU`, in the rows as `iou_A` / `iou_B`) is below 0.99 for 26 of the 30 web pairs with a silent error and for 13 of 70 right ones; on the 3D-print pairs (pose `random`) for 2 of 3 and for 5 of 232. It misses web pairs 48, 94, 161 and 172 and
3D-print pair 171; 94 and 171 are judge errors by ray parity. One wrong model (745208a7) has 1.0.

**Scanned objects** (60 pairs of Google Scanned Objects, pose `random`, run 50958467673): `pipeline` and `repair` 60 of 60 right at every limit, all judged, no silent error (recounted with run 50990949331). These scans are closed
apart from texture seams, so they are easier than raw scans with holes.

**Weakest point:** some errors rest on few points (5 to 17 on the wrong side), so a pair near 1 % can fall either way; the counts at 0.5 % and 0.2 % show how much that matters.
