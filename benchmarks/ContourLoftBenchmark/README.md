# ContourLoftBenchmark

Scaling of `ContourLoft` (docs/internal/design/CONTOUR_LOFT.md section 6): O(m n) triangle evaluations and O(m n log2 n) search
steps of 10 states each. Inputs: two wavy closed curves (radius 10 and 8, five lobes) one unit apart, m and n vertices.
The "ns per m n log2 n" column is flat when the search scales as claimed.

```
dotnet run --project benchmarks/ContourLoftBenchmark -c Release          # median of 5 runs per row
dotnet run --project benchmarks/ContourLoftBenchmark -c Release -- quick # 1 run, small sizes
```

Results (cloud container, 4 cores, the search is serial; commit 47a5d6c plus this README):

| m | n | m n | cost | median ms | ns per m n log2 n | status |
|---:|---:|---:|---|---:|---:|---|
| 256 | 256 | 65536 | area | 42.5 | 81.01 | Success |
| 256 | 256 | 65536 | constant (search only) | 27.0 | 51.42 | Success |
| 256 | 256 | 65536 | area + slope 1:1 | 99.2 | 189.18 | Success |
| 256 | 256 | 65536 | area + self-int. check | 35.8 | 68.28 | Success |
| 512 | 512 | 262144 | area | 142.8 | 60.53 | Success |
| 512 | 512 | 262144 | constant (search only) | 148.9 | 63.12 | Success |
| 512 | 512 | 262144 | area + slope 1:1 | 435.5 | 184.60 | Success |
| 512 | 512 | 262144 | area + self-int. check | 141.9 | 60.14 | Success |
| 1024 | 1024 | 1048576 | area | 634.6 | 60.52 | Success |
| 1024 | 1024 | 1048576 | constant (search only) | 559.1 | 53.32 | Success |
| 1024 | 1024 | 1048576 | area + slope 1:1 | 1677.9 | 160.02 | Success |
| 1024 | 1024 | 1048576 | area + self-int. check | 636.7 | 60.72 | Success |
| 2048 | 2048 | 4194304 | area | 2805.6 | 60.81 | Success |
| 2048 | 2048 | 4194304 | constant (search only) | 2401.6 | 52.05 | Success |
| 2048 | 2048 | 4194304 | area + slope 1:1 | 6869.2 | 148.88 | Success |
| 2048 | 2048 | 4194304 | area + self-int. check | 2715.1 | 58.85 | Success |
| 4096 | 1024 | 4194304 | area | 2572.5 | 61.33 | Success |
| 4096 | 1024 | 4194304 | constant (search only) | 2180.8 | 51.99 | Success |
| 4096 | 1024 | 4194304 | area + slope 1:1 | 6644.7 | 158.42 | Success |
| 4096 | 1024 | 4194304 | area + self-int. check | 2602.2 | 62.04 | Success |
| 16384 | 256 | 4194304 | area | 2289.0 | 68.22 | Success |
| 16384 | 256 | 4194304 | constant (search only) | 2036.9 | 60.71 | Success |
| 16384 | 256 | 4194304 | area + slope 1:1 | 6387.8 | 190.37 | Success |
| 16384 | 256 | 4194304 | area + self-int. check | 2173.6 | 64.78 | Success |

Before the inner-loop rewrite and the cached slope factors (commit 3273331, same machine, a review agent running alongside, so
the older numbers are an upper bound): 2048 x 2048 "area" 5192 ms, "constant" 4090 ms, "area + slope 1:1" 9949 ms; the
rewrite gives the same bands bit for bit (27 inputs compared, `/tmp` probe, not committed). Before the fix of the per-row
reset (commit 708d637) a 2048 x 2048 run did not finish within 10 minutes (O(m n^2)).

Reading: about 50-60 ns per m n log2 n for the search, the exact slope oracle adds about 100 ns per candidate
triangle pair (2 m n calls), the exact self-intersection check of the band is below the noise. At the default
`MaxCells` (2^22) a call takes about 3 s, 7 s with the slope oracle.

## Stack (stage 2, `ContourLoftStack`, docs/internal/design/CONTOUR_LOFT.md section 10)

```
dotnet run --project benchmarks/ContourLoftBenchmark -c Release -- stack          # median of 3 runs per row
dotnet run --project benchmarks/ContourLoftBenchmark -c Release -- stack quick
```

33 slices: one contour (an ellipse of n vertices) for 8 slices, then two (n vertices each) for 8, and so on (four switches: two
branches, two merges). "contained": the two pieces lie inside the single contour (the bridge is at the slice's plane, no
intermediate vertices); "cut": they stick out of it (the pieces of the overlap at an intermediate plane). `CapEnds`, exact
self-intersection check of the whole mesh, no refinement. Results (cloud container, 4 cores, serial):

| slices | n per contour | pieces | status | vertices | triangles | median ms | ms per slab |
|---:|---:|---|---|---:|---:|---:|---:|
| 33 | 100 | contained | Success | 4900 | 9804 | 641.6 | 20.1 |
| 33 | 100 | cut | Success | 5532 | 11068 | 388.5 | 12.1 |
| 33 | 400 | contained | Success | 19600 | 39204 | 5951.4 | 186.0 |
| 33 | 400 | cut | Success | 22088 | 44180 | 6169.1 | 192.8 |
| 33 | 1000 | contained | Success | 49000 | 98004 | 40131.9 | 1254.1 |
| 33 | 1000 | cut | Success | 55200 | 110404 | 42578.0 | 1330.6 |

Reading: the time is the stage 1 search of each slab (a composite contour of 2n vertices against n: about 1.3 s at n = 1000, as
the stage 1 table above for 2048 x 1024); the overlay, the bridges and the exact check of the whole mesh are small against it.

## Lowered saddle (`ContourLoftStack.LoweredSaddle`, docs/internal/design/CONTOUR_LOFT.md section 10.11)

```
dotnet run --project benchmarks/ContourLoftBenchmark -c Release -- saddle
```

Contained branches and merges (a contour that holds the contours of the other slice), `CapEnds`, with and without the roof; the
dihedral angle is the angle between the normals of the two triangles of every edge that is not an input contour edge (the cap
edges are among them, as in the numbers of the PR). Cloud container, one run after a warm-up:

| case | roof | vertices | triangles | max dihedral at non-contour edges | ms |
|---|---|---:|---:|---:|---:|
| 1 to 2, r4 -> 2 x r1.6 | bridged composite | 96 | 188 | 41.9 deg | 11.9 |
| 1 to 2, r4 -> 2 x r1.6 | LoweredSaddle | 112 | 220 | 33.3 deg | 10.0 |
| 1 to 3, ellipse 7 x 3 -> 3 x r1.5 | bridged composite | 120 | 236 | 55.2 deg | 23.4 |
| 1 to 3, ellipse 7 x 3 -> 3 x r1.5 | LoweredSaddle | 150 | 296 | 36.6 deg | 35.1 |
| 1 to 2, dissimilar r10 -> r2, r5 | bridged composite | 96 | 188 | 20.6 deg | 13.8 |
| 1 to 2, dissimilar r10 -> r2, r5 | LoweredSaddle | 123 | 242 | 13.2 deg | 10.3 |
| 2 to 1, 2 x r1.6 -> r4 | bridged composite | 96 | 188 | 41.9 deg | 8.0 |
| 2 to 1, 2 x r1.6 -> r4 | LoweredSaddle | 112 | 220 | 33.3 deg | 18.8 |

Reading: the roof adds 16-30 vertices (the Steiner points of the 20 degree mesher and the midpoints that lift flat triangles off the
slice plane, inside the region between the contours) and
lowers the largest dihedral angle by 8-20 degrees; the crotch between the two branches of the first case is at 0.85 of the slab
(0.15 for the merge) instead of at the plane of the bridge. Times are single runs (JIT and one-off costs show). Before the midpoints (#3555) 1 to 3 had
29.7 degrees at 140 vertices, with flat faces in the slice plane.

