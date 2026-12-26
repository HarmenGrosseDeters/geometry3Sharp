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

**Known results first:** 40 folded sheets with a closed formula check library and judge. Then four planted faults (shifted distance, wrong source, wrong triangle, detour) have to be reported, or the
program prints `CANARY FAIL` and stops.
