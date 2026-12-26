# GeodesicJudgeThingi

`PolyhedralGeodesicDistance` on real models against an independent judge (#3930, release gap 3): is any distance, nearest source or path wrong without a sign?

The judge (`judge.cpp`) finds the shortest distances again in 113-bit numbers and shares no code with the library. It needs g++ and libquadmath, so the benchmark runs on Linux; the build
compiles it.

```
dotnet run -c Release --project benchmarks/GeodesicJudgeThingi -- canary              # only the cases with a known result
dotnet run -c Release --project benchmarks/GeodesicJudgeThingi -- <folder of meshes>  # options before the folder: windows=20000000 threads=4
```

On a runner: `real-data-run.yml` with `kind=bench`, `target=GeodesicJudgeThingi`, `usgs=0` and `thingi=N`. No mesh files are committed, and the output has names, counts and times only.

**Per model:** corners at the same place become one vertex. Triangles with a repeated corner or without area, and a third triangle at an edge, are left out and counted. Then three runs with
default settings and random sources (1, 1 and 3 of them), each with paths to 40 vertices and 20 points in triangles. The first run is timed before, with the machine otherwise free.

**Wrong is:**

- a distance off by more than `MaxErrorBound`, a missing one, or one on a part without a source
- a named source that is farther than `Distance` + `MaxErrorBound`
- a path that leaves the triangles it names, has a wrong `Length`, or is longer than the distance by more than `MaxErrorBound` + 1e-6 of the extent (the documented limit)
- an exception

Every status except `Ok` and `PartiallyReached` is a refusal and is counted, as is `TraceFailed`. The judge stops at `windows`; what lies nearer than the place where it stopped is still judged, and
the output says how much that is.

**Known results first:** 40 folded sheets with a closed formula check library and judge, then 40 pairs of sheets that touch at one vertex (a path may run through it). Then planted faults have to be reported (distance too long, too short or missing, wrong
source, wrong triangle, detour, numbers of a path that are not a number), or the program prints `CANARY FAIL` and stops.

## Result (2026-12-26)

100 random Thingi10K models with 100 to 100,000 triangles (seed 20261226), library as on master 882573b4, run 51894074956 of `real-data-run.yml`:

| Result | Models | Runs |
|---|---|---|
| right | 80 | 240 |
| refused, `NonManifoldInput`: parts of the surface touch at a single vertex | 17 | 51 |
| refused, `DegenerateTriangles` | 3 | 9 |
| wrong | 0 | 0 |

- **Which mesh:** the table counts the mesh with equal corners joined and unusable triangles left out (17 models had some). With all triangles that `DMesh3` takes, 76 models are answered, 14 are refused with
  `NonManifoldInput` and 10 with `DegenerateTriangles`.
- **Judged:** 933,107 of 1,074,319 distances (87 %), 340,201 named sources, 13,675 of 13,859 paths. Six runs on the two largest answered models were judged only near the source (35 to 59 % of the vertices).
- **Accuracy:** the largest error is 2.5e-9 of the extent and at most a quarter of the stated one. No path failed.
- **Limit of the statement:** none wrong in 80 answered models means below 3.7 % per answered model at 95 % confidence.
- **Refused models:** seven of the 20 were tried again. After `MeshRobustRepair` all seven were answered, with no wrong result.
- **Time, one source:** median 0.020 s, 90 % below 0.76 s, largest 9.6 s (98,840 triangles). Expected is `0.8 * 1.51e-6 * v^1.284` s for v reached vertices: pygeodesic, fitted on 8 models, scaled to the runner. The
  median factor is 4.1. Nine models are above 10. Of three of them that were profiled, two spend 59 and 77 % of the time in the second check (`SecondAttempt`), and one visits 176 windows for each one it creates.
