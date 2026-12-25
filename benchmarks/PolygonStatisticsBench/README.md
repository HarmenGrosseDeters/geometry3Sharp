# PolygonStatisticsBench

Checks and times `gs.TerrainPolygonStatistics`.

```
dotnet run -c Release --project benchmarks/PolygonStatisticsBench -- procedural tools/PolygonStatisticsJudge/judge.py
dotnet run -c Release --project benchmarks/PolygonStatisticsBench -- real tools/PolygonStatisticsJudge/judge.py <dir>
dotnet run -c Release --project benchmarks/PolygonStatisticsBench -- time
```

- `procedural`: generated terrains and polygons, every result compared with the exact checker.
- `real`: elevation windows (`tools/real_sample.py`) after a canary with a known result. Each window runs as one surface, as surface and reduced surface, and as surface and shifted grid. Windows of up to 1700 nodes go to the checker, larger ones are checked for tiling consistency. Every fifth window has holes punched into it.
- `time`: time and expected time.

## Time (2026-12-25, 4 cores, linux, net10.0)

Expected time is `(1.5 N + sum over polygons of (0.3 I + 5 B + n + 3 J)) / 1000` ms: `N` triangles, `I` triangles inside the polygon, `B` triangles cut by its boundary, `n` polygon edges, `J` cut pieces of two surfaces.

| Triangles | Surfaces | Measured ms | Expected ms | Factor |
|---:|---:|---:|---:|---:|
| 968 | 1 | 7.4 | 2.4 | 3.0 |
| 1936 | 2 | 46.5 | 12.6 | 3.7 |
| 12,168 | 1 | 36.5 | 23.2 | 1.6 |
| 24,336 | 2 | 263 | 151 | 1.7 |
| 500,000 | 1 | 1199 | 857 | 1.4 |
| 1,000,000 | 2 | 10,174 | 6107 | 1.7 |

Each case is warmed up first (up to 100 calls or 3 s): a single warm-up call leaves the small cases in unoptimised JIT code and reads up to 17 times the estimate. `N` counts both surfaces. What is above the estimate is the exact integer clipping: with two surfaces every overlapping triangle pair is clipped in `BigInteger`.

One ring of `n` points on 80,000 triangles (one warm-up call, then one timed call):

| Ring points | Measured ms | Expected ms | Factor |
|---:|---:|---:|---:|
| 1000 | 165 | 142 | 1.2 |
| 10,000 | 380 | 151 | 2.5 |
| 100,000 | 1207 | 241 | 5.0 |

The edges of a ring are searched by their y range, so a long ring is not compared edge by edge with itself (39 s for 100,000 points without that). The estimate counts 1 µs per edge; the exact checks and cuts cost about 10 µs per edge. A ring with many edges at the same height range (a comb) is still compared pairwise within that range.
