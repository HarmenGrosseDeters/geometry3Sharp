cuts 169, exact 169, refused (would overhang) 0, fall-backs 0, overhang cells committed 0, seam mismatches 0, wall 94.4 s
empty shells removed: 0, seam snaps 84, seam splits 2
per cut ms: mean 52.7, p50 41.6, p95 155.4, max 274.3
volume: exact 40729 m3, booked 40722 m3 (-0.02 %)
| phase | sum s | % of cut wall | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| dig.boolean | 7.98 | 89.6 | 37.5 | 133.9 |
| dig.check_cpu | 0.74 | 8.3 | 2.1 | 19.7 |
| dig.chunks | 0.02 | 0.3 | 0.0 | 0.1 |
| dig.commit | 0.00 | 0.0 | 0.0 | 0.0 |
| dig.cutter | 0.01 | 0.1 | 0.0 | 0.1 |
| dig.footprint | 0.07 | 0.8 | 0.2 | 0.5 |
| dig.repair_cpu | 8.02 | 90.1 | 31.3 | 165.5 |
| dig.seams | 0.14 | 1.6 | 0.8 | 2.5 |
| dig.view | 0.66 | 7.4 | 2.1 | 17.7 |
| lib.assembly | 1.24 | 13.9 | 3.0 | 23.0 |
| lib.classification | 0.72 | 8.1 | 0.0 | 23.0 |
| lib.input | 0.09 | 1.0 | 0.0 | 4.0 |
| lib.intersections | 11.69 | 131.3 | 60.0 | 208.0 |
| lib.merge | 0.45 | 5.1 | 0.0 | 10.0 |
| lib.setup | 0.38 | 4.3 | 0.0 | 15.0 |
| lib.simplify | 0.41 | 4.6 | 0.0 | 8.0 |
| lib.triangulation | 0.49 | 5.5 | 0.0 | 14.0 |
chunk triangles before: p50 10788, p95 18432, sum 1618680
cutter triangles: p50 12, p95 12, sum 2028
chunks: p50 10, p95 16, sum 1422
chunks changed: p50 6, p95 9, sum 794
candidate pairs: p50 1857, p95 3372, sum 266325
intersecting pairs: p50 420, p95 647, sum 55132
rounding crossings: p50 0, p95 0, sum 0
mode=parallel  wall=94.41 s  cpu=103.01 s  avg_cores=1.09/4 (27.3%)
parallel_batches=0  parallel_multicut_batches=0  parallel_exc_steps=0  overlap_fallbacks=0  exact_chunks=336  exact_tris=383086
terrain_sha256=60ec0b500df0665ef5cb8fbc178602359e227ae972c872652782622d50cd1462
cutlog_sha256=72b0acc218053630659208bd7ade9168fb5c579414b9bf8a8f06ce00e1327437
cutscsv_sha256=1d8c0c2c3e59354f310aeba24a297e743b9a012536933d575b09879d1d91b99e
grid-mode removed 40736 m3 (grid cuts 0); refused 0; pullback retries 0; strips pulled back 0; strips skipped (ground above the reach) 0; overhang columns in the world 0
downward folds in the world: 1459 triangles in 47 chunks, plan area 1.99E-10 m2, largest triangle 4.09E-12 m2; old fold area inside cut chunks (not judged): sum 7.09E-10 m2, max per cut 3.77E-11 m2
