# GeodesicJudgeThingi

`PolyhedralGeodesicDistance` on real models against an independent judge (#3930, release gap 3): is any distance, nearest source or path wrong without a sign?

The judge (`judge.cpp`) finds the shortest distances again in 113-bit numbers and shares no code with the library. It needs g++ and libquadmath, so the benchmark runs on Linux; the build
compiles it.

```
dotnet run -c Release --project benchmarks/GeodesicJudgeThingi -- canary              # only the cases with a known result
dotnet run -c Release --project benchmarks/GeodesicJudgeThingi -- <folder of meshes>  # options before the folder: windows=20000000 threads=4
```

On a runner: `real-data-run.yml` with `kind=bench`, `target=GeodesicJudgeThingi`, `usgs=0` and `thingi=N`. No mesh files are committed, and the output has names, counts and times only.

**Per model:** corners at the same place become one vertex. Triangles with a repeated corner and a third triangle at an edge are left out and counted. Triangles without area are
kept: the library gets them, and the judge gets the same surface without them, made by a few lines of its own in `Program.cs`. If that fails, they are left out and counted too. Then three runs with
default settings and random sources (1, 1 and 3 of them), each with paths to 40 vertices, 20 points well inside triangles, 10 next to a corner or an edge and 10 on edges (the last two since
PR 4211; the results of 2026-12-26 are without them). The first run is timed before, with the machine otherwise free.

**Wrong is:**

- a distance off by more than `MaxErrorBound`, a missing one, or one on a part without a source
- a point of a triangle without area (up to 20 a run) with another distance than the same point of the triangle it is glued to; the program finds that one by a walk of its own
- a named source that is farther than `Distance` + `MaxErrorBound`
- a path that leaves the triangles it names, has a wrong `Length`, or is longer than the distance by more than `MaxErrorBound` + 1e-6 of the extent (the documented limit)
- a `Distance` of a path that is off by more than that (at a vertex: more than `MaxErrorBound`), or too short after a proven run; distances of points beyond the stated error alone are counted
- an exception

Every status except `Ok` and `PartiallyReached` is a refusal and is counted, as is `TraceFailed`. The judge does not take meshes with a triangle lower than 1e-27 of the
extent: its numbers can't tell there whether two borders touch. It stops at `windows`; what lies nearer than the place where it stopped is still judged, and
the output says how much that is.

**Known results first:** 40 folded sheets with a closed formula check library and judge, then 40 pairs of sheets that touch at one vertex (a path may run through it) and a sheet with triangles without area. Then planted faults have to be reported (distance too long, too short or missing, wrong
source, wrong triangle, detour, numbers of a path that are not a number), or the program prints `CANARY FAIL` and stops.

## Results (2026-12-27)

### Third and fourth run: thin parts and triangles without area

100 random Thingi10K models each, library at 49feffa6 (PRs 4211 and 4223), files as they are except for what is named above under "Per model". The third run repeats the models of the second one (seed 20261227), of which 10 of the 19 refused ones were used to design the change. The fourth one has 100 new models (seed 20261229; one of them, 78323, was also in the third).

| | Third run (51944786932) | Fourth run, new models (52048257340) |
|---|---|---|
| answered in all runs | 97 of 100 (80 before) | 97 of 100 |
| refused, `DegenerateTriangles` | 2 (19 before) | 3 |
| refused, `WindowLimit` | 1 | 0 |
| wrong distance, source or path | 0 | 0 |
| distances judged | 1,155,189 of 1,215,524 | 1,192,748 of 1,238,441 |
| paths judged; `TraceFailed` | 22,019 of 22,146; 8 | 21,529 of 21,633; 2 |
| largest error, parts of the extent | 7.1e-13 | 3.7e-7, and the run states that much |
| time, one source: median, 90 %, largest | 0.041, 0.86, 5.5 s | 0.08, 1.3, 7.3 s |

- **What stays refused:** triangles that are only nearly flat, at most about 1e-16 of the extent high (four files), triangles without area at an open border (one) and the work limit (one). The five with `DegenerateTriangles` are answered after `MeshRobustRepair`; there only the status was checked.
- **Read `MaxErrorBound`:** it is usually near rounding, but next to needles it can be large (117019: 3.7e-7 of the extent), and the error was then as large.
- **Limit of the statement:** 3 of 100 new files refused means up to about 9 % at 95 % confidence. In 13 of 583 answered runs the judge stopped at its work limit and checked only a part.

## Results (2026-12-26)

### Second run: the library runs through touching vertices

100 random Thingi10K models (seed 20261227, three of them also in the first run), library at 4a3d28e0, run 51904544483. "Untouched" are the 78 models in which every triangle has an area; from the other 22 the program leaves some triangles out.

| | Models as in the file (one run each) | Untouched models (three runs each) | All models, unusable triangles left out (three runs each) |
|---|---|---|---|
| answered | 80 of 100 | 232 of 234 | 291 of 300 |
| refused, `DegenerateTriangles` | 19 | 0 | 7 |
| refused, `WindowLimit` | 1 | 2 | 2 |
| wrong | - | 0 | 0 |

- **The last column says too much.** The first one is what a caller gets for a file, the middle one what the class does where every triangle has an area. A triangle without area can join its neighbours. Leaving it out then opens a slit, and paths go around it: right for that mesh, too long for the surface (up to half of the extent on the models compared).
- **Triangles without area:** `MeshRobustRepair` is the way to remove them. It was tried on 9 of the 19 refused files: all 9 were answered in all runs that were finished (26 of 27), with no wrong result.
- **Judged:** 1,143,691 of 1,208,389 distances (95 %), 402,076 named sources, 16,525 of 16,624 paths. Two paths ended with `TraceFailed`; 240 were not available because the distances came from the second attempt.
- **Accuracy:** the largest error is 2.0e-13 of the extent and at most 0.3 % of the stated one.
- **Time, one source:** median 0.044 s, 90 % below 0.86 s, largest 5.5 s. The median factor to the expected time below is 4.3; 11 of 98 models are above 10, the highest 390 (1,294 vertices, 4.6 s).
- **Not finished in time:** one repaired model (3,982 triangles) needed between 0.02 s and more than 240 s, depending on the source. Paths wind around a tongue 0.11 of the extent long and at most 3e-6 wide.

### First run

100 random Thingi10K models with 100 to 100,000 triangles (seed 20261226), library as on master 882573b4, run 51894074956 of `real-data-run.yml`:

| Result | Models | Runs |
|---|---|---|
| right | 80 | 240 |
| refused, `NonManifoldInput`: parts of the surface touch at a single vertex | 17 | 51 |
| refused, `DegenerateTriangles` | 3 | 9 |
| wrong | 0 | 0 |

- **Which mesh:** the table counts the mesh with equal corners joined and unusable triangles left out (17 models had some). With all triangles that `DMesh3` takes, 76 models are answered, 14 are refused with
  `NonManifoldInput` and 10 with `DegenerateTriangles`. Leaving triangles out can open slits, see above; of the 83 untouched models 75 are answered in all runs.
- **Repeated** with a judge that also reports numbers that are not a number (run 51902796326, commit 16e8155e): the same counts.
- **Judged:** 933,107 of 1,074,319 distances (87 %), 340,201 named sources, 13,675 of 13,859 paths. Six runs on the two largest answered models were judged only near the source (35 to 59 % of the vertices).
- **Accuracy:** the largest error is 2.5e-9 of the extent and at most a quarter of the stated one. No path failed.
- **Limit of the statement:** none wrong in 80 answered models means below 3.7 % per answered model at 95 % confidence.
- **Refused models:** seven of the 20 were tried again. After `MeshRobustRepair` all seven were answered, with no wrong result.
- **Time, one source:** median 0.020 s, 90 % below 0.76 s, largest 9.6 s (98,840 triangles). Expected is `0.8 * 1.51e-6 * v^1.284` s for v reached vertices: pygeodesic, fitted on 8 models, scaled to the runner. The
  median factor is 4.1. Nine models are above 10. Of three of them that were profiled, two spend 59 and 77 % of the time in the second check (`SecondAttempt`), and one visits 176 windows for each one it creates.
