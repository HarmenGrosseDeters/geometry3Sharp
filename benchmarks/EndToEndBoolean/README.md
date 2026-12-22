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
- **Judge:** no code of the library. libigl's fast winding number of the files as given says at 20,000 random points what the two solids are (nonzero
  rule; a mesh of negative volume is reversed first). Points where the winding number of a file is not near an integer, or is negative, are not judged.
  A result is the **wrong solid** if more than 1 % of the judged points of A ∪ B are on the wrong side.
- **Validity** (closed, manifold, no self-intersection) is checked with `MeshRobustRepair.NotCleanReasons`, for all tools alike; tiny triangles alone do
  not count against anybody. A solid that only touches itself along an edge or at a vertex, without a crossing, counts as valid; the column "touching itself" counts these.
- **Verdicts:** `right`, `refused`, `flagged` (a bad result that the path itself calls not clean), `silent` (a bad result reported as good).
  A result that is right by both judges although the path calls it not clean (`RoundingClean` false) counts as `right`; the summary counts these on their
  own, because a caller who checks the flag throws them away.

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

Runs 50926218153 (pairs 0 to 119, all paths), 50933438804 and 50934148126 (pairs 0 to 239, own paths). A pair is right when all 9 operations are.

| Path | Pairs 0 to 119 | Both files clean (45) | A defective file (75) | Pairs with a silent error |
|---|---|---|---|---|
| `repair` | 114 (95 %) | 45 | 69 | 4 |
| `pipeline_repair` | 101 (84 %) | 45 | 56 | 3 |
| `pipeline` | 100 (83 %) | 45 | 55 | 0 |
| `exact` | 98 (82 %) | 44 | 54 | 2 |
| `repair_manifold` | 99 (82 %) | 43 | 56 | 20 |
| `manifold` | 51 (42 %) | 43 | 8 | 44 |
| `meshfix_manifold` | 50 (42 %) | 30 | 20 | 67 |

Counted from the rows, not a path of the library: `pipeline`, and where it refuses `repair`. That order was found on pairs 0 to 119 (118 of 120) and
registered before pairs 120 to 239, where it gives 119 of 120 (`repair` alone 116, `pipeline` alone 93).
Of the 237 pairs, 3 (72, 225, 228) contain a result that `ExactMeshBoolean` flags as not clean although neither judge finds a defect; without them it is 234 = 98 %.
Manifold documents that its input must not intersect itself, and MeshFix keeps one part of a model by design.

**Web models** (100 Objaverse pairs, pose `random`; the judge can decide in 55): `pipeline` 6 right, `repair` 38, both in the order above 39 = 71 %, with 24 of
165 operations silently wrong. Most of these files are many thin open parts; `Solidify` loses walls thinner than its grid.
A second sample (pairs 100 to 199, 50 judgeable) gives the same picture: `pipeline` 8, `repair` 36, in the order above 37 = 74 %. Both samples: 76 of 105 = 72 %, or 73 = 70 %
without the pairs flagged as not clean (9, 112, 145).

**The repair's own measure** (`ResultVolumeIoU`, in the rows as `iou_A` / `iou_B`) is below 0.99 for 13 of the 14 web pairs with a silent error and for both real
defects of the Thingi10K pairs (68655, 148764). It is also below 0.99 for 5 of 232 right Thingi10K pairs and 8 of 38 right web pairs. One wrong model (745208a7) has 1.0.

**Scanned objects** (60 pairs of Google Scanned Objects, pose `random`, run 50958467673): `pipeline` and `repair` 60 of 60 right, no silent error. These scans are closed
apart from texture seams, so they are easier than raw scans with holes.
