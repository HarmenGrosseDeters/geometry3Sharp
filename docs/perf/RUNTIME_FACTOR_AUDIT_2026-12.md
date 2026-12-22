# Runtime audit: closed below 20 s, but how far from the possible time?

2026-12-21, master `89780520`. Question (owner): 20 s finds slow places, but work then stops at 5 s without anyone knowing whether 5 s is near the optimum. This page takes the cases that were closed or accepted under the 20 s rule and gives each an expected time and a factor, by the rule in [benchmark-rules.md](../qa/benchmark-rules.md#how-fast-should-it-be-time-against-expected-time).

**Result.** Of 19 cases, 6 are near the expected time (rows 4, 11, 13, 15, 16, 17), 6 have a gap of roughly 3 to 10 (rows 1, 2, 5, 6, 8, 10), 4 are above 10 (rows 3, 7, 12, 14), and 3 cannot be judged yet (rows 9, 18, 19). Two cases were closed as "below 20 s" with a gap nobody had named: the mitered offset of a wave sheet (#2464), and the fan-capped cylinders (#2230), whose closing number came from a nearly unrotated solid. #2230 is open again. One of the size exceptions in force, 90151, was granted without an expected time.

## The cases, by importance

"Runner" is a GitHub-hosted runner, "local" the 4-core cloud container at 2.3 GHz. Expected times from primitives use the cost table of the rule. All are ranges, good to about a factor of 2 to 3.

| # | Case and size | Time now (before) | Expected, and from what | Factor | State |
|---|---|---|---|---|---|
| 1 | `MeshOffset` at 0.5 % distance, 207 models, median output about 1.5M triangles (size from the larger run of #3201), with `RefineUncertified`; 4-core runner | 35.6 s | 12.4 s OpenVDB at half our cell, which it needs to come near our accuracy (83 % of the cases pass, ours 97 %); 2.3 s at our cell (66 % pass) | 3 at half cell; 15 at the same cell | open, #3201 |
| 2 | Repair, solidify step: 113906 (48k triangles in, 169k out); 2-core runner | 93 s (143) | about 10 s: the share of the exact path in the same run (#2429, not demonstrated) | about 9, low confidence | open, #2429; 1.1M winding queries that sum 1,947 triangles each |
| 3 | The same step: 47567 (1.9k triangles in, 157k out) and 98925 (702 triangles); 2-core runner | 24.8 s and 11.7 s (13.2) | 47567: 0.6 s, measured with the opt-in `RawInputReference`, which gives another output (the exact surface). For today's grid alone 5 to 8 s of its 1.6M to 2.2M queries. 98925: about 3.5 s with one grid level less, also clean (#2429) | 47567: about 40, or 3 to 5 if the grid stays; 98925: at least 3 | open, #2429; the cause is the grid of a thin wall, not the cost per query; 98925 is below 20 s and must not drop out |
| 4 | Convex decomposition, 100 real models; 4 cores, 1 thread | median 9.9 s (15.1) | CoACD 12.2 s | 0.75 on matched models | hard for both, not proven near the optimum |
| 5 | The same on a smooth torus, 5k and 20k triangles (concavity 0.1, at most 16 hulls, 30 iterations, merge on); local, 4 threads | 7.8 s and 12.2 s with PR 3232 (19.2 and 15.9) | CoACD 1.7 to 2.2 s and 3.7 s | 3.5 to 4.6 and 3.2 | open, #3130, which reports 122 s for the 20k torus with these settings on another machine and master; not reproduced here. The search is about two thirds of the rest |
| 6 | `MeshMiteredOffset`, wave sheet 24 x 24, double-sided: 1,152 triangles to 15,020; local | 8.1 to 9.1 s (30 on 2 cores) | 1.5 to 2 s: Manifold unites the 1,152 face prisms in 0.3 s, and prisms, wedges and corners together cost 5 to 6 times that | 5 to 6 | closed as below 20 s (#2464) |
| 7 | Swept volume of 99468 and 99467 along an axis; runner | 21 and 23 s | 0.5 and 0.6 s: the same solids in a general direction | about 40 | open, #3085, PR 3234 |
| 8 | Exact boolean, 24 normal and 12 large pairs; 4-core runner | 127 ms and 1.0 s | 16 to 19 % of the time: measured floor per phase; Manifold needs about a third of our time | 5 to 6 | documented, parked by the owner |
| 9 | Repair of 90151 (424k triangles, open): the volume check; 2-core runner | 19 to 20 s of 42.6 s | none. A query costs about 200 us and sums 4,400 to 5,500 triangles (#2818), which is normal for this method (40 to 100 us on 4 cores, [primitives](../qa/benchmark-rules.md)); whether the method is needed is open | unknown | size exception granted without an expected time |
| 10 | Boolean of 55928 with itself, 15.1M pieces; 4 cores | 312 s (412) | 67 s that identical-output changes cannot remove | 4.7 | size exception; no reference run found |
| 11 | Tets, L-shape at alpha 1/400: 153k vertices, 697k tets; 2 cores | 30.7 s (147); 15.6 s on 4 cores, local | about 10 s on 2 cores: the two wraps take 13.9 s and row 16 allows at most a factor of 2 there, so 7 s; the insertions come on top | about 3 | closed (#2120) although above 20 s. Named cause: refinement takes 13.4 s, and about 90 % of its trial insertions are rejected |
| 12 | Quad crease ladder (opt-in), median; runner | 43 s | default path 3.5 s, QuadriFlow 1.2 s | 12 to 36 | folded into #2535; other quality, so only an indication |
| 13 | 2D mesher coarsening, 200k triangles; 1 thread | 9.4 s (15.4) | about 3.3 s: our mesher creates triangles at 16 us each (a floor of our method, not of the task) | about 3 | closed (#1990); low confidence |
| 14 | Boolean on a snapped fan-capped cylinder tilted by 37 degrees, 128k triangles; local | 20 s | 1.2 s: the same solid at 0.65 degrees; 0.2 to 0.7 s at our normal boolean rate | at least 17 | **reopened** (#2230). It was closed at 3.4 s (65), measured at 0.65 degrees; synthetic. With boxes aligned to the mesh ([SELF_JOIN_STARS.md](../design/SELF_JOIN_STARS.md) section 9): boolean 1.6 s, pipeline 7.4 s, factor about 6; the rest is `DMesh3.CompactCopy` |
| 15 | Geodesics #3218: 5,576 triangles, 51,667 windows; local | 0.5 s with PR 3227 (174) | 0.1 to 0.2 s: 2 to 3 us per window plus start-up (a floor of our method) | 2.5 to 5, mostly start-up | near the optimum when warm |
| 16 | Alpha wrap, slowest models: 0.6 to 1.2M raw triangles; 4-core runner | 41 to 44 s (82) | CGAL 85 s against our 20 s (median raw wrap of the 20 slowest, 1 against 4 threads); no identical-accuracy change reaches 2x | below 2 | justified exception (#2226, #2430) |
| 17 | Orientation rays of four rotated 718k models; runner | 3.4 s each (37) | 2.7 s: two rays per triangle at 3.7 us on 2 cores | about 1.3 | near the optimum with PR 3184 |
| 18 | `TerrainSafetyLines`, slope 30, tolerance 0.05; local | 8.5 s (67.5) | 55 ns per relaxation is a normal unit cost; whether 153M relaxations are needed is not known | unknown | closed (#2101) |
| 19 | Collision sweep, 1M triangles | 24 s serial, 9 to 10 s parallel (121 / 41) | needs the number of touching boxes, which was not recorded | unknown | documented limit (#866) |

Repair of 170991 (#3104) also closed at 19.95 s, 0.05 s below the alarm. Its issue now states an estimate of about 6 s and a factor of 3.5: two attempts that end rejected run before the wrap. The Reducer is 6.5 to 8.4 times slower than meshoptimizer (29 to 40 times with the self-intersection guard); the owner dropped that goal on 2026-12-21, so it is accepted and not ranked.

## Did the closing test use the hard case?

#2230 was closed on a test that passed radians to a parameter in degrees, so its "37 degree" solid was tilted by 0.65 degrees. In all tests and benchmarks this is the only call of that kind. The other closed procedural cases were repeated here in a tilted position and at three sizes (local, 4 cores, one run each, master `546ccc59`):

| Case | Sizes | As closed | Turned by 37 degrees |
|---|---|---:|---:|
| #2230, cylinder minus box, snapped | 32k / 64k / 128k triangles | 0.4 / 0.8 / 1.2 s (0.65 degrees) | **1.4 / 3.5 / 20.0 s** |
| #2464, wave sheet | 8 / 16 / 24 cells per side | 2.5 / 3.7 / 8.1 s | 1.6 / 3.2 / 6.2 s |
| #2120, L-shape | alpha 1/200, 1/300, 1/400 | 5.0 / 8.2 / 15.6 s | 3.3 / 7.2 / 15.8 s |
| #1990, square, coarsening | 10k / 41k / 167k triangles | 0.4 / 1.0 / 3.1 s | 0.3 / 1.0 / 2.3 s |

In this one position (one axis, one angle, one run each) only #2230 is slower. The cylinder also grows faster than its size: `NotCleanReason` alone takes 1.0 / 3.5 / 13.7 s. The remaining closures rest on real models (#3104, #2226, #2430, #866) or on the input of their issue (#2101).

## What the cases show

- **A normal cost per piece proves nothing.** An icosphere offset cost a normal 23 us per piece at 21 s. Its fix cut the pieces from 924,008 to 8,860 and the time to 0.27 s (#2299). Row 6 is the same operation on an open sheet.
- **A slow reference does not close a case.** On real models CoACD is slower than we are (row 4). On a smooth torus it is 3 to 5 times faster (row 5), and Qhull builds the hulls that our search spends its time on 3 to 6 times faster than `ConvexHull3`.
- **Some cases above 20 s are fine.** An exact geodesic run on a rough terrain of 200k triangles takes 23.0 s here. pygeodesic, which uses the same class of method, needs 15.9 s, and both grow alike (table below). That is a factor of 1.4, so size explains it.

Exact geodesics, one source, local, 1 thread (distances agree to 7e-15):

| Surface | Triangles | Ours | pygeodesic | Factor |
|---|---:|---:|---:|---:|
| rough terrain | 20k / 80k / 200k | 0.41 / 4.4 / 23.0 s | 0.22 / 2.6 / 15.9 s | 1.9 / 1.7 / 1.4 |
| flat plane | 200k | 1.5 s | 13.1 s | 0.11 |

## Limits

- **Expected times are estimates.** Rows 3, 6 and 11 are good to about a factor of 2. They scale counts and rates between machines, and row 6 uses hulls that only approximate our wedges and corners. Only the order of magnitude counts.
- **Corrections of 2026-12-21 and 22.** Rows 2, 3 and 9 first used winding-number costs of clean spheres. The review of PR 3251 then found the wrong angle of row 14, too low expected times in rows 6 and 11, a circular one in row 9 and the recorded query counts for row 3.
- **Row 3 compares two outputs.** 0.6 s belongs to the exact surface, today's result is a re-meshed one. Whether that output may become the default is an owner decision (#2429).
- **Row 5 and the geodesics table are procedural.** They calibrate the estimate. The real-data verdict for the decomposition is row 4.
- **CoACD's concavity measure differs from ours.** Row 5 was run with both of its settings (1.7 to 3.8 s) and gave 6 to 11 pieces against our 6.
- **Rows 1 to 3, 8 to 10, 12, 16 and 17 quote earlier runs** from their issues and design notes; they were not repeated.
- **Local times are one run** for rows 5 and 6 and for the 200k rough terrain; the primitives are medians.

Sources: rows 1 to 3 #2623, #3201, #2429; 4 `benchmarks/ConvexDecompositionBenchmark`; 7 #3085; 8 [BOOLEAN_ALGORITHM.md](../design/BOOLEAN_ALGORITHM.md) section 12; 9 and 10 [qa/README.md](../qa/README.md), #2431, #2818, #2409; 11 `benchmarks/TetMeshBenchmark`; 12 [QUAD_REFERENCE_THINGI10K.md](QUAD_REFERENCE_THINGI10K.md), #2809; 13 #1990, #1319; 14 #2230; 15 PR 3227; 16 [alpha-wrap-and-repair.md](../roadmap/alpha-wrap-and-repair.md), #2430; 17 PR 3184; 18 `benchmarks/TerrainSafetySlope`; 19 #866. Measured for this page: 5, 6, 14, the tilted repeats, the geodesics table and the primitives (the cost of all solids in row 6 comes from the review of PR 3251), with CoACD 1.0.14, pygeodesic 0.1.11, manifold3d 4.0.0 and scipy's Qhull.
