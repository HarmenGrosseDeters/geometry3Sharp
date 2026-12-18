cuts 169, exact 169, refused (would overhang) 0, fall-backs 0, overhang cells committed 0, seam mismatches 0, wall 75.6 s
empty shells removed: 0, seam snaps 84, seam splits 2
per cut ms: mean 33.5, p50 30.8, p95 104.1, max 159.8
volume: exact 40729 m3, booked 40722 m3 (-0.02 %)
| phase | sum s | % of cut wall | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| dig.boolean | 4.99 | 88.2 | 27.2 | 93.2 |
| dig.check_cpu | 0.58 | 10.3 | 1.7 | 13.2 |
| dig.chunks | 0.02 | 0.3 | 0.0 | 0.1 |
| dig.commit | 0.00 | 0.0 | 0.0 | 0.0 |
| dig.cutter | 0.00 | 0.1 | 0.0 | 0.0 |
| dig.footprint | 0.06 | 1.0 | 0.2 | 0.4 |
| dig.repair_cpu | 5.27 | 93.2 | 23.4 | 110.6 |
| dig.seams | 0.14 | 2.4 | 0.7 | 2.8 |
| dig.view | 0.43 | 7.6 | 1.6 | 11.2 |
| lib.assembly | 0.76 | 13.4 | 1.0 | 16.0 |
| lib.classification | 0.39 | 6.9 | 0.0 | 9.0 |
| lib.input | 0.06 | 1.0 | 0.0 | 3.0 |
| lib.intersections | 7.54 | 133.3 | 40.0 | 136.0 |
| lib.merge | 0.36 | 6.3 | 0.0 | 11.0 |
| lib.setup | 0.16 | 2.9 | 0.0 | 5.0 |
| lib.simplify | 0.20 | 3.6 | 0.0 | 8.0 |
| lib.triangulation | 0.21 | 3.7 | 0.0 | 5.0 |
chunk triangles before: p50 10788, p95 18432, sum 1618680
cutter triangles: p50 12, p95 12, sum 2028
chunks: p50 10, p95 16, sum 1422
chunks changed: p50 6, p95 9, sum 794
candidate pairs: p50 1857, p95 3372, sum 266325
intersecting pairs: p50 420, p95 647, sum 55132
rounding crossings: p50 0, p95 0, sum 0
mode=parallel  wall=75.64 s  cpu=88.85 s  avg_cores=1.17/4 (29.4%)
parallel_batches=0  parallel_multicut_batches=0  parallel_exc_steps=0  overlap_fallbacks=0  exact_chunks=336  exact_tris=383086
terrain_sha256=60ec0b500df0665ef5cb8fbc178602359e227ae972c872652782622d50cd1462
cutlog_sha256=72b0acc218053630659208bd7ade9168fb5c579414b9bf8a8f06ce00e1327437
cutscsv_sha256=1d8c0c2c3e59354f310aeba24a297e743b9a012536933d575b09879d1d91b99e
grid-mode removed 40736 m3 (grid cuts 0); refused 0; pullback retries 0; strips pulled back 0; strips skipped (ground above the reach) 0; overhang columns in the world 0
downward folds in the world: 1459 triangles in 47 chunks, plan area 1.99E-10 m2, largest triangle 4.09E-12 m2; old fold area inside cut chunks (not judged): sum 7.09E-10 m2, max per cut 3.77E-11 m2
