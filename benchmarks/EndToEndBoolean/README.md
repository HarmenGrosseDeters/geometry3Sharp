# EndToEndBoolean

How often does the whole way from a file to a boolean result work on real models as they are, including the defective ones? The other real-data runs
start from filtered clean models (`BooleanComparison`, `thingi-pairs`) or stop after the repair (`RepairFidelityThingi`).

- **Models:** pairs drawn at random from all Thingi10K files up to 200k triangles (`end_to_end.py plan`, seed 20261222); no filter on quality. Each pair
  is scaled to a longest side of 1 and placed in three poses: `random` (rotated), `flush` (lowest points in one plane, exactly coplanar where both have
  a flat bottom) and `near` (as `flush`, tilted by 1e-7 rad). Union, intersection and difference each.
- **Other sources:** `--source objaverse-all` (web models, CC-BY and CC0 only, from the random list over all 160 metadata shards: use it for every new
  sample), `--source objaverse` (metadata shard 000-077 only, to repeat the published and registered pairs) and `--source gso` (Google Scanned Objects), through
  `RealDataModulesThingi/scanned_sets.py`. Every mesh of a file is read, as `StandardMeshReader.ReadMergedMesh` does (#3266), so that older refs of the library can be measured too.
- **Paths:** `exact` (`ExactMeshBoolean` on the file), `pipeline` (`SolidBooleanPipeline` defaults), `pipeline_repair` (the pipeline with
  `AutoRepairThenRobust` and `ByNesting`), `repair` (`MeshRobustRepair` of both, then `ExactMeshBoolean`: the way the guide recommends),
  `repair_raw` (the same with `RawInputReference`); as black boxes
  `manifold` (with its `merge()`), `meshfix_manifold` (MeshFix, then Manifold) and `repair_manifold` (our repair, then Manifold). `E2E_PATHS=repair,pipeline` runs only these, `E2E_POSES=random` only this pose.
- **Judge:** libigl's fast winding number of `A.off` and `B.off` says at 20,000 random points what the two solids are (nonzero rule; a mesh of negative volume is reversed first). The library reads, scales and
  poses the files that the judge gets, so a part that the reader drops would be missing for the judge too; `end_to_end.py import` compares the reader with libigl's
  (for glb files, which libigl does not read, with trimesh, there with node transforms and winding).
- **Closed parts with mixed orientation** (registered on #1786, comments 7940785341 and 7945820750, each before its code): in such a part some triangles are flipped, so its winding number means nothing. A part (triangles connected over edges, corners at the same
  position are one vertex) whose edges all have an even number of triangles, and which has an edge that does not cancel, is judged by the parity of ray crossings (majority of three directions) with the sign of its volume, measured from its own corners. Parts with holes keep the winding number, and so does
  a part with a sheet that is there several times (two triangles with a common edge that lie on each other and face the same way), because parity would cancel the sheet.
  Limits: where such a part overlaps itself without repeated triangles, parity says outside for the doubly covered region. A thin-walled part or cavity with a few percent of its area
  flipped in one patch (3 % at a wall of 0.02 of its size, 7 % at 0.05), or any part with about half of it flipped, can get the wrong sign: then a cavity is filled, or a solid inside another one is cut out.
  A coarse, strongly curved open sheet stored several times with other diagonals can pass as closed and is then judged empty.
- **Not judged:** points where the winding number of a file is not near an integer, or is negative. A pair is judged only if at least 80 % of the points and at least 200 points of A ∪ B are (in every pose); the others have their own column and are never right.
- **Wrong solid:** at least 5 points, and more than 1 % of the solid the operation should give, are on the wrong side, or a vertex lies outside both sample boxes. The summary also counts at 0.5 % and 0.2 %.
- **Validity** (closed, manifold, no self-intersection) is checked with `MeshRobustRepair.NotCleanReasons`, for all tools alike; tiny triangles alone do
  not count against anybody. A solid that only touches itself along an edge or at a vertex, without a crossing, counts as valid; the column "touching itself" counts these.
- **Verdicts:** `right`, `refused`, `flagged` (a bad result that the path itself calls not clean), `silent` (a bad result reported as good), `unmeasured` (an answer without a result file or a check). A row that failed or a file that cannot be read
  is a failure of every path and stays in the denominator. A result that is right by both judges although the path calls it not clean (`RoundingClean` false) counts as `right`; the summary counts these on their own, because a caller who checks the
  flag throws them away.
- **Pairs:** the first table of `summary` counts pairs whose operations are right in every pose, for each path and for "pipeline, then repair" (the pipeline's answer, and the repaired one where it refuses; not a path of the library).
- **Canary:** results planted with a known verdict go through the same code (50 of them, and the counting of the summary). 23 of 23 hand mutants of the judge fail it, among them all of the review of #3265, and 13 of 14 of the parity rule (the last, one ray instead of the majority, changes nothing on closed parts). Its amendment: 16 of 16.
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
The parity rule and its amendment came after that. The truth of every published pair was computed again with them (runs 51027358259, 51027362455 and 51031258795), and the 8 3D-print and 4 web pairs that can be judged and whose truth changes were run again (51016522483, 51019396463, library at 9aef0763); every result that can be compared is the same mesh as before.
Without the amendment (comment 7945356367) web pair 173 counted as wrong; that was an error of the judge.
A pair is right when all its operations are. "Not flagged" leaves out the pairs with a result that the path itself calls not clean although neither judge finds a defect.

**3D-print files** (Thingi10K, three poses, 9 operations; runs 50933438804 and 50934148126, 9 multi-part pairs from 50941272613; pairs 240 to 359 from run 50967854445):

| Path | Pairs 0 to 239 (all judged) | Not flagged | At 0.5 % / 0.2 % | A defective file (164) | Pairs with a silent error | Pairs 240 to 359 (119 judged) |
|---|---|---|---|---|---|---|
| `pipeline`, then `repair` | **238 (99.2 %)** | 235 | 235 / 234 | 162 | 2 | 115 |
| repair on refusal (PR #3268, one call) | not run | | | | | **115 (97 %)** |
| `repair` | 231 (96 %) | 227 | 228 / 227 | 155 | 4 | 113 |
| `pipeline` | 193 (80 %) | 193 | 193 / 193 | 117 | 0 | 87 |

The order "pipeline, then repair" was found on pairs 0 to 119 (120 of 120) and registered before pairs 120 to 239, where it gives 118 of 120. The two left are 171 and 205; the file of 171 is not closed, so the parity rule does not apply, but a separate ray trace says its result is right.
All paths, on 113 of the pairs 0 to 119 (4 multi-part pairs and the 3 pairs changed by the parity rule were not repeated with the black boxes):

| Path | Right | Both files clean (45) | A defective file (68) | Pairs with a silent error |
|---|---|---|---|---|
| `repair` | 110 | 45 | 65 | 2 |
| `pipeline_repair` | 98 | 45 | 53 | 2 |
| `pipeline` | 98 | 45 | 53 | 0 |
| `repair_manifold` | 96 | 43 | 53 | 17 |
| `exact` | 95 | 44 | 51 | 2 |
| `manifold` | 51 | 43 | 8 | 41 |
| `meshfix_manifold` | 47 | 30 | 17 | 63 |

Manifold documents that its input must not intersect itself, and MeshFix keeps one part of a model by design.

**Web models** (Objaverse, pose `random`, 3 operations). **Limit:** every web number here comes from metadata shard 000-077, one of 160 (about 2,500
usable objects); it is not a rate of the whole collection:

| Path | Pairs 0 to 99 (56 judged) | Pairs 100 to 199 (49 judged) |
|---|---|---|
| `pipeline`, then `repair` | 39 | 34 |
| repair on refusal (PR #3268) | 35 | 32 |
| `repair` | 38 | 33 |
| `pipeline` | 6 | 7 |

Both samples, "pipeline, then repair": 73 of 105 = 70 % (70 not flagged, 67 at 0.5 %, 64 at 0.2 %). After `repair`, 58 of 315 operations are silently wrong. The parity rule made pair 94 right, and 53 can be judged now and fails (no answer in 120 s). Most of these files are many thin open parts; `Solidify` loses walls thinner than its grid.

**The repair's own measure** (`ResultVolumeIoU`, in the rows as `iou_A` / `iou_B`) is below 0.99 for 26 of the 29 web pairs with a silent error and for 13 of 71 right ones; on the 3D-print pairs (pose `random`) for 2 of 3 and for 5 of 234. It misses web pairs 48, 161 and 172 and
3D-print pair 171, which is right by ray parity. One wrong model (745208a7) has 1.0.

**Scanned objects** (60 pairs of Google Scanned Objects, pose `random`, run 50958467673): `pipeline` and `repair` 60 of 60 right at every limit, all judged, no silent error (recounted with runs 50990949331 and 51031258795). These scans are closed
apart from texture seams, so they are easier than raw scans with holes.

**Weakest point:** some errors rest on few points (5 to 17 on the wrong side), so a pair near 1 % can fall either way; the counts at 0.5 % and 0.2 % show how much that matters.
