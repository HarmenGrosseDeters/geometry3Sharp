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
| 968 | 1 | 6.2 | 2.4 | 2.6 |
| 1936 | 2 | 38.0 | 12.6 | 3.0 |
| 12,168 | 1 | 39.4 | 23.2 | 1.7 |
| 24,336 | 2 | 222 | 151 | 1.5 |
| 500,000 | 1 | 1130 | 857 | 1.3 |
| 1,000,000 | 2 | 9303 | 6107 | 1.5 |

Each case is warmed up first (up to 100 calls or 3 s): a single warm-up call leaves the small cases in unoptimised JIT code and reads up to 17 times the estimate. `N` counts both surfaces. What is above the estimate is the exact integer clipping: with two surfaces every overlapping triangle pair is clipped in `BigInteger`.

One long ring on 80,000 triangles (one warm-up call, then one timed call):

| Shape | Ring points | Measured ms | Expected ms | Factor |
|---|---:|---:|---:|---:|
| circle | 1000 | 173 | 142 | 1.2 |
| circle | 10,000 | 343 | 151 | 2.3 |
| circle | 100,000 | 989 | 241 | 4.1 |
| rectangle 128 x 128 | 1000 | 155 | 137 | 1.1 |
| rectangle 128 x 128 | 10,000 | 423 | 146 | 2.9 |
| rectangle 128 x 128 | 100,000 | 1668 | 236 | 7.1 |
| comb, 250 teeth of 98 m | 1003 | 1271 | 738 | 1.7 |

The edges of a ring are searched in a tree over their boxes, and the winding number takes a whole stretch of a ring that lies to the right of the point from its two ends. So long straight sides and teeth are not compared edge by edge with each other (without that: 39 s for the circle of 100,000 points, 266 s for the rectangle). The estimate counts 1 µs per edge; the exact checks and cuts cost up to 15 µs per edge.

Holes on 80,000 triangles (`time` mode for the slanted ones; one warm-up call, then one timed call). A slanted hole is a parallelogram 0.05 m wide running 90 m east and 90 m north, so the box of each long edge covers most of the polygon:

| Holes | Measured ms | Expected ms | Factor |
|---|---:|---:|---:|
| 100 slanted | 671 | 390 | 1.7 |
| 1000 slanted | 17,900 | 2820 | 6.3 |

Two things keep the slanted holes this low: a hole edge whose line misses a triangle is left out of its cut, and the side of a point against an edge is decided in doubles where their rounding cannot change it. Without both, 1000 slanted holes took 257 s. What is left of the factor is the winding number of the cut points, which looks at every long edge (#4103).
