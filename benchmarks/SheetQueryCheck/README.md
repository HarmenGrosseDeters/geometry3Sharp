# SheetQueryCheck

Judge for `MeshSheetQuery2d` (issue #3981): `check.py` recomputes sheets, hits, barycentric weights, heights and wall intervals in exact fractions, without library
code, and compares them with a dump of the library's answers. `python3 check.py --selftest` plants 15 errors into a correct result, which it must reject.

The dumps come from the module `sheets` of [RealDataModulesThingi](../RealDataModulesThingi/README.md), which calls the judge and deletes the dump:

```
dotnet build benchmarks/RealDataModulesThingi/RealDataModulesThingi.csproj -c Release
T=benchmarks/RealDataModulesThingi/bin/Release/net10.0/RealDataModulesThingi.dll
dotnet $T canary-sheets sheets              # known answer: three sheets
dotnet $T <mesh file> sheets                # any mesh; z is up
```

## Runs on GitHub runners

`sheets <data folder>` runs one case per file of the folder (meshes, and `.tif` elevation windows read as a triangle mesh), after the judge's self-test and the
canary. It prints a `row|` line per case, `CANARY PASS` and `REAL-DATA SUMMARY`, which is what the manual workflow `real-data-run.yml`
([pull request 3991](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3991)) asks of a benchmark: `kind` = `bench`, `target` = `RealDataModulesThingi`,
`args` = `sheets`, `ref` = the commit to test, and `usgs`, `thingi`, `seed`, `window`, `max_tris` for the sample.

A check of this form on 2 elevation windows (USGS 3DEP, 80 x 80 nodes) and 3 raw Thingi10K meshes (108 to 31,000 triangles, seed 7): 5 of 5 passed,
query time 0.29 to 1.27 times the expected time, build time 0.08 to 0.46 times.

## Pilot, 2026-12-25 (4 cloud CPU cores, net10.0, tiered compilation off)

Four clean Thingi10K models (the first four of the seeded list) and one terrain tile (AWS Terrain Tiles, 300 x 300 nodes), 2,000 queries each: plan positions of
vertices, midpoints of edges and random points. No disagreement with the judge and no difference under 2^10 and 2^-10, with `wallNormalZ` 0 and 1e-6.

| case | triangles | sheets | build ms | query µs (expected) | candidates per query |
|---|---|---|---|---|---|
| Thingi10K 107586 | 3,348 | 31 | 1.2 | 2.4 (3.8) | 13.9 |
| Thingi10K 161092 | 13,272 | 220 | 5.5 | 3.3 (4.2) | 16.1 |
| Thingi10K 271300 | 2,160 | 24 | 0.8 | 1.6 (3.3) | 11.4 |
| Thingi10K 56954 | 4,060 | 9 | 1.5 | 1.9 (2.2) | 6.1 |
| terrain | 178,802 | 1 | 35 | 2.0 (1.8) | 3.8 |

Expected before the run: build `triangles * 1 µs`, query `1 µs + 0.2 µs * candidates`.

Five more files drawn from all raw Thingi10K meshes (open and broken ones included, seed 3981): no disagreement either.

| raw file | triangles | sheets (with 1e-6) | share of queries on a wall | build ms | query µs (expected) |
|---|---|---|---|---|---|
| 1312950 | 3,312 | 261 (260) | 0.23 | 1.2 | 4.0 (2.8) |
| 416558 | 49,430 | 43 (43) | 0.00 | 17 | 3.6 (2.1) |
| 42632 | 428 | 26 (26) | 0.34 | 0.2 | 4.6 (3.9) |
| 48131 | 520 | 6 (6) | 0.07 | 0.2 | 1.5 (3.1) |
| 83852 | 1,972 | 113 (55) | 0.36 | 0.9 | 7.5 (5.8) |
