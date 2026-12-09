### Coverage

1325 cases, methods cgal_epeck, manifold, ours; strata from the row's features, the feature table or the row itself ("unknown": none decides).

| axis | populated / strata | cases per stratum | under-sampled (< 30) | empty | unknown |
|---|---|---|---|---|---|
| scale | 4 / 4 | small 379, medium 802, large 120, asymmetric 24 | asymmetric | – | 0 |
| validity | 4 / 6 | clean-manifold 886, multi-component 328, self-intersecting 1, non-manifold-degenerate 4 | self-intersecting, non-manifold-degenerate | open-far, open-crossed | 106 |
| contact | 4 / 5 | generic-transverse 921, exact-coplanar 59, near-coincident 60, disjoint-contained 179 | – | exact-touch-pinch | 106 |
| density | 4 / 4 | sparse 93, moderate 125, dense-local 398, face-amplified 484 | – | – | 225 |
| combinatorial | 3 / 3 | normal 1154, high-valence-hub 12, large-planar-patch 53 | high-valence-hub | – | 106 |
| rounding | 2 / 3 | well-shaped 310, sliver-rich 790 | – | micro-cluster-prone | 225 |
| coordinates | 0 / 4 | – | – | unit-origin, far-from-origin, scale-mismatch, full-mantissa | 1325 |
| operation | 2 / 4 | binary 1219, short-chain 106 | – | deep-chain, n-ary | 0 |

2-way coverage: 159 of 473 cells have a case (34 %); 314 blind spots.

Worst stratum for ours: contact = near-coincident: clean 99.2 %, broken or failed 0.0 % of 120 operations.

### Outcomes per stratum

| axis | stratum | method | cases | operations | rejected | failed | clean | degenerate-only | emptied by rule | broken | clean (95 % Wilson, without the emptied) | max identity error | removed components | effort-limit hits | clean of which pinched |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 89 | 267 | 0 | 8 | 129 | 29 | 0 | 101 | 42-54 % | 5.3e-12 | – | – | 5 |
| scale | small | manifold | 377 | 1131 | 0 | 0 | 881 | 234 | 0 | 16 | 75-80 % | 3.1e-14 | – | – | 5 |
| scale | small | ours | 379 | 1137 | 0 | 0 | 1102 | 0 | 34 | 1 | 99-100 % | 1.3e-07 | 506 | 0 | 13 |
| scale | medium | cgal_epeck | 223 | 641 | 8 | 26 | 376 | 83 | 0 | 148 | 56-63 % | 3.9e-12 | – | – | 0 |
| scale | medium | manifold | 702 | 2106 | 0 | 0 | 1277 | 806 | 0 | 23 | 59-63 % | 3.6e-10 | – | – | 2 |
| scale | medium | ours | 802 | 2406 | 0 | 0 | 2362 | 1 | 42 | 1 | 100-100 % | 1.3e-08 | 6839 | 6 | 28 |
| scale | large | cgal_epeck | 5 | 9 | 3 | 0 | 4 | 2 | 0 | 0 | 30-90 % | 1.3e-14 | – | – | 0 |
| scale | large | manifold | 117 | 351 | 0 | 0 | 79 | 272 | 0 | 0 | 18-27 % | 3.0e-08 | – | – | 0 |
| scale | large | ours | 120 | 360 | 0 | 0 | 358 | 0 | 2 | 0 | 99-100 % | 2.8e-10 | 102 | 0 | 1 |
| scale | asymmetric | cgal_epeck | 4 | 12 | 0 | 0 | 5 | 4 | 0 | 3 | 19-68 % | 4.1e-15 | – | – | 0 |
| scale | asymmetric | manifold | 23 | 69 | 0 | 0 | 57 | 12 | 0 | 0 | 72-90 % | 3.3e-14 | – | – | 0 |
| scale | asymmetric | ours | 24 | 72 | 0 | 0 | 71 | 0 | 1 | 0 | 95-100 % | 2.4e-11 | 4 | 0 | 0 |
| validity | clean-manifold | cgal_epeck | 173 | 519 | 0 | 16 | 275 | 73 | 0 | 155 | 49-57 % | 2.9e-14 | – | – | 5 |
| validity | clean-manifold | manifold | 886 | 2658 | 0 | 0 | 1653 | 973 | 0 | 32 | 60-64 % | 5.0e-13 | – | – | 7 |
| validity | clean-manifold | ours | 886 | 2658 | 0 | 0 | 2604 | 0 | 53 | 1 | 100-100 % | 1.3e-07 | 1752 | 1 | 18 |
| validity | multi-component | cgal_epeck | 46 | 138 | 0 | 4 | 87 | 21 | 0 | 26 | 55-71 % | 2.1e-13 | – | – | 0 |
| validity | multi-component | manifold | 328 | 984 | 0 | 0 | 631 | 346 | 0 | 7 | 61-67 % | 5.4e-13 | – | – | 0 |
| validity | multi-component | ours | 328 | 984 | 0 | 0 | 976 | 1 | 7 | 0 | 99-100 % | 1.7e-08 | 182 | 2 | 5 |
| validity | self-intersecting | manifold | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 6.0e-15 | – | – | 0 |
| validity | self-intersecting | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 4.2e-15 | 0 | 0 | 0 |
| validity | non-manifold-degenerate | manifold | 4 | 12 | 0 | 0 | 7 | 5 | 0 | 0 | 32-81 % | 3.0e-08 | – | – | 0 |
| validity | non-manifold-degenerate | ours | 4 | 12 | 0 | 0 | 12 | 0 | 0 | 0 | 76-100 % | 2.8e-11 | 0 | 0 | 0 |
| validity | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 0 | 71 | 52-64 % | 5.3e-12 | – | – | 0 |
| validity | unknown | ours | 106 | 318 | 0 | 0 | 298 | 0 | 19 | 1 | 98-100 % | 5.6e-10 | 5517 | 3 | 19 |
| contact | generic-transverse | cgal_epeck | 87 | 261 | 0 | 0 | 210 | 51 | 0 | 0 | 75-85 % | 2.9e-14 | – | – | 0 |
| contact | generic-transverse | manifold | 921 | 2763 | 0 | 0 | 1522 | 1241 | 0 | 0 | 53-57 % | 3.0e-08 | – | – | 0 |
| contact | generic-transverse | ours | 921 | 2763 | 0 | 0 | 2763 | 0 | 0 | 0 | 100-100 % | 7.1e-09 | 0 | 0 | 0 |
| contact | exact-coplanar | cgal_epeck | 59 | 177 | 0 | 11 | 113 | 39 | 0 | 14 | 57-71 % | 2.1e-13 | – | – | 5 |
| contact | exact-coplanar | manifold | 59 | 177 | 0 | 0 | 107 | 57 | 0 | 13 | 53-67 % | 2.3e-14 | – | – | 2 |
| contact | exact-coplanar | ours | 59 | 177 | 0 | 0 | 176 | 0 | 0 | 1 | 97-100 % | 1.3e-07 | 97 | 0 | 23 |
| contact | near-coincident | cgal_epeck | 60 | 180 | 0 | 9 | 0 | 4 | 0 | 167 | 0-2 % | 3.1e-14 | – | – | 0 |
| contact | near-coincident | manifold | 60 | 180 | 0 | 0 | 148 | 6 | 0 | 26 | 76-87 % | 2.4e-13 | – | – | 5 |
| contact | near-coincident | ours | 60 | 180 | 0 | 0 | 119 | 1 | 60 | 0 | 95-100 % | 2.8e-09 | 1837 | 3 | 0 |
| contact | disjoint-contained | cgal_epeck | 13 | 39 | 0 | 0 | 39 | 0 | 0 | 0 | 91-100 % | 7.7e-15 | – | – | 0 |
| contact | disjoint-contained | manifold | 179 | 537 | 0 | 0 | 517 | 20 | 0 | 0 | 94-98 % | 5.0e-13 | – | – | 0 |
| contact | disjoint-contained | ours | 179 | 537 | 0 | 0 | 537 | 0 | 0 | 0 | 99-100 % | 2.8e-13 | 0 | 0 | 0 |
| contact | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 0 | 71 | 52-64 % | 5.3e-12 | – | – | 0 |
| contact | unknown | ours | 106 | 318 | 0 | 0 | 298 | 0 | 19 | 1 | 98-100 % | 5.6e-10 | 5517 | 3 | 19 |
| density | sparse | cgal_epeck | 7 | 21 | 0 | 0 | 21 | 0 | 0 | 0 | 85-100 % | 7.7e-15 | – | – | 0 |
| density | sparse | manifold | 93 | 279 | 0 | 0 | 270 | 9 | 0 | 0 | 94-98 % | 5.0e-13 | – | – | 0 |
| density | sparse | ours | 93 | 279 | 0 | 0 | 279 | 0 | 0 | 0 | 99-100 % | 2.8e-13 | 0 | 0 | 0 |
| density | moderate | cgal_epeck | 10 | 30 | 0 | 0 | 30 | 0 | 0 | 0 | 89-100 % | 6.6e-15 | – | – | 0 |
| density | moderate | manifold | 125 | 375 | 0 | 0 | 333 | 42 | 0 | 0 | 85-92 % | 1.0e-13 | – | – | 0 |
| density | moderate | ours | 125 | 375 | 0 | 0 | 375 | 0 | 0 | 0 | 99-100 % | 9.8e-14 | 0 | 0 | 0 |
| density | dense-local | cgal_epeck | 34 | 102 | 0 | 0 | 87 | 15 | 0 | 0 | 77-91 % | 2.9e-14 | – | – | 0 |
| density | dense-local | manifold | 398 | 1194 | 0 | 0 | 629 | 565 | 0 | 0 | 50-55 % | 5.4e-13 | – | – | 0 |
| density | dense-local | ours | 398 | 1194 | 0 | 0 | 1194 | 0 | 0 | 0 | 100-100 % | 7.1e-09 | 0 | 0 | 0 |
| density | face-amplified | cgal_epeck | 49 | 147 | 0 | 0 | 111 | 36 | 0 | 0 | 68-82 % | 1.1e-14 | – | – | 0 |
| density | face-amplified | manifold | 484 | 1452 | 0 | 0 | 807 | 645 | 0 | 0 | 53-58 % | 3.0e-08 | – | – | 0 |
| density | face-amplified | ours | 484 | 1452 | 0 | 0 | 1452 | 0 | 0 | 0 | 100-100 % | 1.9e-09 | 0 | 0 | 0 |
| density | unknown | cgal_epeck | 221 | 629 | 11 | 34 | 265 | 67 | 0 | 252 | 39-47 % | 5.3e-12 | – | – | 5 |
| density | unknown | manifold | 119 | 357 | 0 | 0 | 255 | 63 | 0 | 39 | 67-76 % | 2.4e-13 | – | – | 7 |
| density | unknown | ours | 225 | 675 | 0 | 0 | 593 | 1 | 79 | 2 | 99-100 % | 1.3e-07 | 7451 | 6 | 42 |
| combinatorial | normal | cgal_epeck | 211 | 633 | 0 | 19 | 345 | 93 | 0 | 176 | 51-58 % | 2.1e-13 | – | – | 5 |
| combinatorial | normal | manifold | 1154 | 3462 | 0 | 0 | 2131 | 1293 | 0 | 38 | 60-63 % | 3.0e-08 | – | – | 6 |
| combinatorial | normal | ours | 1154 | 3462 | 0 | 0 | 3401 | 1 | 59 | 1 | 100-100 % | 1.3e-07 | 1932 | 3 | 22 |
| combinatorial | high-valence-hub | cgal_epeck | 2 | 6 | 0 | 0 | 3 | 0 | 0 | 3 | 19-81 % | 5.3e-15 | – | – | 0 |
| combinatorial | high-valence-hub | manifold | 12 | 36 | 0 | 0 | 18 | 17 | 0 | 1 | 34-66 % | 5.0e-13 | – | – | 0 |
| combinatorial | high-valence-hub | ours | 12 | 36 | 0 | 0 | 35 | 0 | 1 | 0 | 90-100 % | 3.7e-11 | 2 | 0 | 0 |
| combinatorial | large-planar-patch | cgal_epeck | 6 | 18 | 0 | 1 | 14 | 1 | 0 | 2 | 55-91 % | 8.6e-15 | – | – | 0 |
| combinatorial | large-planar-patch | manifold | 53 | 159 | 0 | 0 | 145 | 14 | 0 | 0 | 86-95 % | 3.7e-14 | – | – | 1 |
| combinatorial | large-planar-patch | ours | 53 | 159 | 0 | 0 | 159 | 0 | 0 | 0 | 98-100 % | 3.2e-14 | 0 | 0 | 1 |
| combinatorial | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 0 | 71 | 52-64 % | 5.3e-12 | – | – | 0 |
| combinatorial | unknown | ours | 106 | 318 | 0 | 0 | 298 | 0 | 19 | 1 | 98-100 % | 5.6e-10 | 5517 | 3 | 19 |
| rounding | well-shaped | cgal_epeck | 26 | 78 | 0 | 0 | 76 | 2 | 0 | 0 | 91-99 % | 1.3e-14 | – | – | 0 |
| rounding | well-shaped | manifold | 310 | 930 | 0 | 0 | 688 | 242 | 0 | 0 | 71-77 % | 5.0e-13 | – | – | 0 |
| rounding | well-shaped | ours | 310 | 930 | 0 | 0 | 930 | 0 | 0 | 0 | 100-100 % | 1.1e-10 | 0 | 0 | 0 |
| rounding | sliver-rich | cgal_epeck | 74 | 222 | 0 | 0 | 173 | 49 | 0 | 0 | 72-83 % | 2.9e-14 | – | – | 0 |
| rounding | sliver-rich | manifold | 790 | 2370 | 0 | 0 | 1351 | 1019 | 0 | 0 | 55-59 % | 3.0e-08 | – | – | 0 |
| rounding | sliver-rich | ours | 790 | 2370 | 0 | 0 | 2370 | 0 | 0 | 0 | 100-100 % | 7.1e-09 | 0 | 0 | 0 |
| rounding | unknown | cgal_epeck | 221 | 629 | 11 | 34 | 265 | 67 | 0 | 252 | 39-47 % | 5.3e-12 | – | – | 5 |
| rounding | unknown | manifold | 119 | 357 | 0 | 0 | 255 | 63 | 0 | 39 | 67-76 % | 2.4e-13 | – | – | 7 |
| rounding | unknown | ours | 225 | 675 | 0 | 0 | 593 | 1 | 79 | 2 | 99-100 % | 1.3e-07 | 7451 | 6 | 42 |
| coordinates | unknown | cgal_epeck | 321 | 929 | 11 | 34 | 514 | 118 | 0 | 252 | 53-59 % | 5.3e-12 | – | – | 5 |
| coordinates | unknown | manifold | 1219 | 3657 | 0 | 0 | 2294 | 1324 | 0 | 39 | 61-64 % | 3.0e-08 | – | – | 7 |
| coordinates | unknown | ours | 1325 | 3975 | 0 | 0 | 3893 | 1 | 79 | 2 | 100-100 % | 1.3e-07 | 7451 | 6 | 42 |
| operation | binary | cgal_epeck | 219 | 657 | 0 | 20 | 362 | 94 | 0 | 181 | 51-59 % | 2.1e-13 | – | – | 5 |
| operation | binary | manifold | 1219 | 3657 | 0 | 0 | 2294 | 1324 | 0 | 39 | 61-64 % | 3.0e-08 | – | – | 7 |
| operation | binary | ours | 1219 | 3657 | 0 | 0 | 3595 | 1 | 60 | 1 | 100-100 % | 1.3e-07 | 1934 | 3 | 23 |
| operation | short-chain | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 0 | 71 | 52-64 % | 5.3e-12 | – | – | 0 |
| operation | short-chain | ours | 106 | 318 | 0 | 0 | 298 | 0 | 19 | 1 | 98-100 % | 5.6e-10 | 5517 | 3 | 19 |

### Timing on the shared subset

Per stratum: operations that all of cgal_epeck, manifold, ours solved (clean or degenerate-only). Ratios are per operation, method over ours. PAR-2 over the whole stratum (an operation not solved counts 2 x 300 s).

| axis | stratum | method | shared / operations | median ms | p90 ms | max ms | > 5 s | > 20 s | shifted geomean ms | ratio median | ratio geomean | ratio p90 | PAR-2 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 152 / 261 | 24 | 344 | 1427 | 0 | 0 | 40 | 0.24 | 0.26 | 0.92 | 243.7 |
| scale | small | manifold | 152 / 261 | 23 | 51 | 159 | 0 | 0 | 23 | 0.17 | 0.18 | 0.33 | 36.8 |
| scale | small | ours | 152 / 261 | 134 | 364 | 955 | 0 | 0 | 125 | 1.00 | 1.00 | 1.00 | 2.7 |
| scale | medium | cgal_epeck | 286 / 381 | 67 | 244 | 5415 | 1 | 0 | 74 | 0.22 | 0.23 | 0.62 | 149.7 |
| scale | medium | manifold | 286 / 381 | 40 | 112 | 334 | 0 | 0 | 46 | 0.14 | 0.15 | 0.24 | 36.3 |
| scale | medium | ours | 286 / 381 | 292 | 592 | 5253 | 1 | 0 | 300 | 1.00 | 1.00 | 1.00 | 0.8 |
| scale | large | cgal_epeck | 6 / 6 | 199 | 283 | 283 | 0 | 0 | 193 | 0.38 | 0.41 | 0.59 | 0.2 |
| scale | large | manifold | 6 / 6 | 124 | 166 | 166 | 0 | 0 | 123 | 0.24 | 0.26 | 0.36 | 0.1 |
| scale | large | ours | 6 / 6 | 496 | 722 | 722 | 0 | 0 | 473 | 1.00 | 1.00 | 1.00 | 0.5 |
| scale | asymmetric | cgal_epeck | 9 / 9 | 115 | 310 | 310 | 0 | 0 | 150 | 0.33 | 0.35 | 1.11 | 0.2 |
| scale | asymmetric | manifold | 9 / 9 | 52 | 114 | 114 | 0 | 0 | 66 | 0.15 | 0.15 | 0.33 | 0.1 |
| scale | asymmetric | ours | 9 / 9 | 502 | 892 | 892 | 0 | 0 | 431 | 1.00 | 1.00 | 1.00 | 0.5 |
| validity | clean-manifold | cgal_epeck | 345 / 519 | 56 | 291 | 2147 | 0 | 0 | 58 | 0.22 | 0.23 | 0.64 | 197.8 |
| validity | clean-manifold | manifold | 345 / 519 | 35 | 93 | 334 | 0 | 0 | 37 | 0.15 | 0.16 | 0.31 | 37.0 |
| validity | clean-manifold | ours | 345 / 519 | 257 | 566 | 2323 | 0 | 0 | 224 | 1.00 | 1.00 | 1.00 | 1.7 |
| validity | multi-component | cgal_epeck | 108 / 138 | 71 | 344 | 5415 | 1 | 0 | 78 | 0.26 | 0.30 | 1.03 | 130.6 |
| validity | multi-component | manifold | 108 / 138 | 35 | 98 | 265 | 0 | 0 | 38 | 0.15 | 0.15 | 0.28 | 30.5 |
| validity | multi-component | ours | 108 / 138 | 254 | 525 | 5253 | 1 | 0 | 242 | 1.00 | 1.00 | 1.00 | 0.7 |
| contact | generic-transverse | cgal_epeck | 261 / 261 | 62 | 188 | 496 | 0 | 0 | 57 | 0.24 | 0.24 | 0.59 | 0.1 |
| contact | generic-transverse | manifold | 261 / 261 | 40 | 112 | 334 | 0 | 0 | 42 | 0.18 | 0.19 | 0.35 | 0.1 |
| contact | generic-transverse | ours | 261 / 261 | 235 | 525 | 892 | 0 | 0 | 210 | 1.00 | 1.00 | 1.00 | 0.3 |
| contact | exact-coplanar | cgal_epeck | 150 / 177 | 54 | 590 | 4277 | 0 | 0 | 79 | 0.20 | 0.24 | 1.11 | 85.0 |
| contact | exact-coplanar | manifold | 150 / 177 | 32 | 72 | 272 | 0 | 0 | 34 | 0.11 | 0.11 | 0.18 | 44.1 |
| contact | exact-coplanar | ours | 150 / 177 | 299 | 776 | 2882 | 0 | 0 | 286 | 1.00 | 1.00 | 1.00 | 3.9 |
| contact | near-coincident | cgal_epeck | 3 / 180 | 746 | 5415 | 5415 | 1 | 0 | 584 | 0.78 | 0.55 | 1.03 | 586.7 |
| contact | near-coincident | manifold | 3 / 180 | 52 | 265 | 265 | 0 | 0 | 74 | 0.05 | 0.07 | 0.13 | 86.7 |
| contact | near-coincident | ours | 3 / 180 | 955 | 5253 | 5253 | 1 | 0 | 1008 | 1.00 | 1.00 | 1.00 | 1.3 |
| contact | disjoint-contained | cgal_epeck | 39 / 39 | 51 | 93 | 128 | 0 | 0 | 36 | 0.22 | 0.23 | 0.48 | 0.0 |
| contact | disjoint-contained | manifold | 39 / 39 | 23 | 43 | 52 | 0 | 0 | 22 | 0.15 | 0.15 | 0.25 | 0.0 |
| contact | disjoint-contained | ours | 39 / 39 | 145 | 396 | 735 | 0 | 0 | 141 | 1.00 | 1.00 | 1.00 | 0.2 |
| density | sparse | cgal_epeck | 21 / 21 | 18 | 108 | 128 | 0 | 0 | 28 | 0.17 | 0.19 | 0.43 | 0.0 |
| density | sparse | manifold | 21 / 21 | 18 | 40 | 50 | 0 | 0 | 18 | 0.14 | 0.14 | 0.25 | 0.0 |
| density | sparse | ours | 21 / 21 | 122 | 427 | 735 | 0 | 0 | 128 | 1.00 | 1.00 | 1.00 | 0.2 |
| density | moderate | cgal_epeck | 30 / 30 | 24 | 87 | 93 | 0 | 0 | 28 | 0.21 | 0.19 | 0.48 | 0.0 |
| density | moderate | manifold | 30 / 30 | 24 | 43 | 52 | 0 | 0 | 22 | 0.16 | 0.17 | 0.28 | 0.0 |
| density | moderate | ours | 30 / 30 | 148 | 342 | 396 | 0 | 0 | 126 | 1.00 | 1.00 | 1.00 | 0.2 |
| density | dense-local | cgal_epeck | 102 / 102 | 38 | 158 | 310 | 0 | 0 | 45 | 0.17 | 0.19 | 0.45 | 0.1 |
| density | dense-local | manifold | 102 / 102 | 35 | 90 | 125 | 0 | 0 | 37 | 0.16 | 0.16 | 0.24 | 0.0 |
| density | dense-local | ours | 102 / 102 | 222 | 511 | 722 | 0 | 0 | 220 | 1.00 | 1.00 | 1.00 | 0.3 |
| density | face-amplified | cgal_epeck | 147 / 147 | 81 | 251 | 496 | 0 | 0 | 75 | 0.29 | 0.32 | 0.81 | 0.1 |
| density | face-amplified | manifold | 147 / 147 | 48 | 149 | 334 | 0 | 0 | 50 | 0.20 | 0.22 | 0.43 | 0.1 |
| density | face-amplified | ours | 147 / 147 | 267 | 570 | 892 | 0 | 0 | 218 | 1.00 | 1.00 | 1.00 | 0.3 |
| density | unknown | cgal_epeck | 153 / 357 | 54 | 597 | 5415 | 1 | 0 | 83 | 0.21 | 0.24 | 1.11 | 338.0 |
| density | unknown | manifold | 153 / 357 | 33 | 72 | 272 | 0 | 0 | 35 | 0.11 | 0.11 | 0.18 | 65.6 |
| density | unknown | ours | 153 / 357 | 299 | 784 | 5253 | 1 | 0 | 294 | 1.00 | 1.00 | 1.00 | 2.6 |
| combinatorial | normal | cgal_epeck | 435 / 633 | 57 | 310 | 5415 | 1 | 0 | 63 | 0.23 | 0.24 | 0.74 | 184.9 |
| combinatorial | normal | manifold | 435 / 633 | 35 | 93 | 334 | 0 | 0 | 37 | 0.15 | 0.16 | 0.29 | 36.1 |
| combinatorial | normal | ours | 435 / 633 | 259 | 552 | 5253 | 1 | 0 | 227 | 1.00 | 1.00 | 1.00 | 1.6 |
| combinatorial | high-valence-hub | cgal_epeck | 3 / 6 | 165 | 165 | 165 | 0 | 0 | 153 | 0.28 | 0.27 | 0.29 | 300.1 |
| combinatorial | high-valence-hub | manifold | 3 / 6 | 114 | 118 | 118 | 0 | 0 | 107 | 0.20 | 0.19 | 0.20 | 100.1 |
| combinatorial | high-valence-hub | ours | 3 / 6 | 592 | 689 | 689 | 0 | 0 | 570 | 1.00 | 1.00 | 1.00 | 0.6 |
| combinatorial | large-planar-patch | cgal_epeck | 15 / 18 | 49 | 124 | 127 | 0 | 0 | 48 | 0.21 | 0.20 | 0.81 | 100.0 |
| combinatorial | large-planar-patch | manifold | 15 / 18 | 32 | 50 | 51 | 0 | 0 | 32 | 0.13 | 0.14 | 0.32 | 0.0 |
| combinatorial | large-planar-patch | ours | 15 / 18 | 224 | 325 | 446 | 0 | 0 | 222 | 1.00 | 1.00 | 1.00 | 0.2 |
| rounding | well-shaped | cgal_epeck | 78 / 78 | 46 | 130 | 180 | 0 | 0 | 36 | 0.22 | 0.21 | 0.45 | 0.1 |
| rounding | well-shaped | manifold | 78 / 78 | 26 | 90 | 118 | 0 | 0 | 27 | 0.17 | 0.18 | 0.33 | 0.0 |
| rounding | well-shaped | ours | 78 / 78 | 162 | 525 | 735 | 0 | 0 | 144 | 1.00 | 1.00 | 1.00 | 0.2 |
| rounding | sliver-rich | cgal_epeck | 222 / 222 | 62 | 218 | 496 | 0 | 0 | 62 | 0.25 | 0.26 | 0.64 | 0.1 |
| rounding | sliver-rich | manifold | 222 / 222 | 40 | 114 | 334 | 0 | 0 | 44 | 0.18 | 0.19 | 0.34 | 0.1 |
| rounding | sliver-rich | ours | 222 / 222 | 244 | 502 | 892 | 0 | 0 | 224 | 1.00 | 1.00 | 1.00 | 0.3 |
| rounding | unknown | cgal_epeck | 153 / 357 | 54 | 597 | 5415 | 1 | 0 | 83 | 0.21 | 0.24 | 1.11 | 338.0 |
| rounding | unknown | manifold | 153 / 357 | 33 | 72 | 272 | 0 | 0 | 35 | 0.11 | 0.11 | 0.18 | 65.6 |
| rounding | unknown | ours | 153 / 357 | 299 | 784 | 5253 | 1 | 0 | 294 | 1.00 | 1.00 | 1.00 | 2.6 |
| coordinates | unknown | cgal_epeck | 453 / 657 | 57 | 293 | 5415 | 1 | 0 | 62 | 0.23 | 0.24 | 0.74 | 183.7 |
| coordinates | unknown | manifold | 453 / 657 | 35 | 93 | 334 | 0 | 0 | 38 | 0.15 | 0.16 | 0.29 | 35.7 |
| coordinates | unknown | ours | 453 / 657 | 256 | 552 | 5253 | 1 | 0 | 228 | 1.00 | 1.00 | 1.00 | 1.5 |
| operation | binary | cgal_epeck | 453 / 657 | 57 | 293 | 5415 | 1 | 0 | 62 | 0.23 | 0.24 | 0.74 | 183.7 |
| operation | binary | manifold | 453 / 657 | 35 | 93 | 334 | 0 | 0 | 38 | 0.15 | 0.16 | 0.29 | 35.7 |
| operation | binary | ours | 453 / 657 | 256 | 552 | 5253 | 1 | 0 | 228 | 1.00 | 1.00 | 1.00 | 1.5 |

<details><summary>2-way blind spots (314)</summary>

- scale=small x validity=open-far
- scale=small x validity=open-crossed
- scale=medium x validity=self-intersecting
- scale=medium x validity=open-far
- scale=medium x validity=open-crossed
- scale=large x validity=self-intersecting
- scale=large x validity=open-far
- scale=large x validity=open-crossed
- scale=asymmetric x validity=self-intersecting
- scale=asymmetric x validity=open-far
- scale=asymmetric x validity=open-crossed
- scale=asymmetric x validity=non-manifold-degenerate
- scale=small x contact=exact-touch-pinch
- scale=medium x contact=exact-touch-pinch
- scale=large x contact=exact-coplanar
- scale=large x contact=exact-touch-pinch
- scale=large x contact=near-coincident
- scale=asymmetric x contact=exact-coplanar
- scale=asymmetric x contact=exact-touch-pinch
- scale=asymmetric x contact=near-coincident
- scale=small x combinatorial=high-valence-hub
- scale=large x combinatorial=large-planar-patch
- scale=small x rounding=micro-cluster-prone
- scale=medium x rounding=micro-cluster-prone
- scale=large x rounding=micro-cluster-prone
- scale=asymmetric x rounding=micro-cluster-prone
- scale=small x coordinates=unit-origin
- scale=small x coordinates=far-from-origin
- scale=small x coordinates=scale-mismatch
- scale=small x coordinates=full-mantissa
- scale=medium x coordinates=unit-origin
- scale=medium x coordinates=far-from-origin
- scale=medium x coordinates=scale-mismatch
- scale=medium x coordinates=full-mantissa
- scale=large x coordinates=unit-origin
- scale=large x coordinates=far-from-origin
- scale=large x coordinates=scale-mismatch
- scale=large x coordinates=full-mantissa
- scale=asymmetric x coordinates=unit-origin
- scale=asymmetric x coordinates=far-from-origin
- scale=asymmetric x coordinates=scale-mismatch
- scale=asymmetric x coordinates=full-mantissa
- scale=small x operation=deep-chain
- scale=small x operation=n-ary
- scale=medium x operation=deep-chain
- scale=medium x operation=n-ary
- scale=large x operation=deep-chain
- scale=large x operation=n-ary
- scale=asymmetric x operation=deep-chain
- scale=asymmetric x operation=n-ary
- validity=clean-manifold x contact=exact-touch-pinch
- validity=multi-component x contact=exact-touch-pinch
- validity=self-intersecting x contact=generic-transverse
- validity=self-intersecting x contact=exact-coplanar
- validity=self-intersecting x contact=exact-touch-pinch
- validity=self-intersecting x contact=near-coincident
- validity=open-far x contact=generic-transverse
- validity=open-far x contact=exact-coplanar
- validity=open-far x contact=exact-touch-pinch
- validity=open-far x contact=near-coincident
- validity=open-far x contact=disjoint-contained
- validity=open-crossed x contact=generic-transverse
- validity=open-crossed x contact=exact-coplanar
- validity=open-crossed x contact=exact-touch-pinch
- validity=open-crossed x contact=near-coincident
- validity=open-crossed x contact=disjoint-contained
- validity=non-manifold-degenerate x contact=exact-coplanar
- validity=non-manifold-degenerate x contact=exact-touch-pinch
- validity=non-manifold-degenerate x contact=near-coincident
- validity=non-manifold-degenerate x contact=disjoint-contained
- validity=self-intersecting x density=sparse
- validity=self-intersecting x density=dense-local
- validity=self-intersecting x density=face-amplified
- validity=open-far x density=sparse
- validity=open-far x density=moderate
- validity=open-far x density=dense-local
- validity=open-far x density=face-amplified
- validity=open-crossed x density=sparse
- validity=open-crossed x density=moderate
- validity=open-crossed x density=dense-local
- validity=open-crossed x density=face-amplified
- validity=non-manifold-degenerate x density=sparse
- validity=non-manifold-degenerate x density=moderate
- validity=self-intersecting x combinatorial=high-valence-hub
- validity=self-intersecting x combinatorial=large-planar-patch
- validity=open-far x combinatorial=normal
- validity=open-far x combinatorial=high-valence-hub
- validity=open-far x combinatorial=large-planar-patch
- validity=open-crossed x combinatorial=normal
- validity=open-crossed x combinatorial=high-valence-hub
- validity=open-crossed x combinatorial=large-planar-patch
- validity=non-manifold-degenerate x combinatorial=high-valence-hub
- validity=non-manifold-degenerate x combinatorial=large-planar-patch
- validity=clean-manifold x rounding=micro-cluster-prone
- validity=multi-component x rounding=micro-cluster-prone
- validity=self-intersecting x rounding=well-shaped
- validity=self-intersecting x rounding=micro-cluster-prone
- validity=open-far x rounding=well-shaped
- validity=open-far x rounding=sliver-rich
- validity=open-far x rounding=micro-cluster-prone
- validity=open-crossed x rounding=well-shaped
- validity=open-crossed x rounding=sliver-rich
- validity=open-crossed x rounding=micro-cluster-prone
- validity=non-manifold-degenerate x rounding=well-shaped
- validity=non-manifold-degenerate x rounding=micro-cluster-prone
- validity=clean-manifold x coordinates=unit-origin
- validity=clean-manifold x coordinates=far-from-origin
- validity=clean-manifold x coordinates=scale-mismatch
- validity=clean-manifold x coordinates=full-mantissa
- validity=multi-component x coordinates=unit-origin
- validity=multi-component x coordinates=far-from-origin
- validity=multi-component x coordinates=scale-mismatch
- validity=multi-component x coordinates=full-mantissa
- validity=self-intersecting x coordinates=unit-origin
- validity=self-intersecting x coordinates=far-from-origin
- validity=self-intersecting x coordinates=scale-mismatch
- validity=self-intersecting x coordinates=full-mantissa
- validity=open-far x coordinates=unit-origin
- validity=open-far x coordinates=far-from-origin
- validity=open-far x coordinates=scale-mismatch
- validity=open-far x coordinates=full-mantissa
- validity=open-crossed x coordinates=unit-origin
- validity=open-crossed x coordinates=far-from-origin
- validity=open-crossed x coordinates=scale-mismatch
- validity=open-crossed x coordinates=full-mantissa
- validity=non-manifold-degenerate x coordinates=unit-origin
- validity=non-manifold-degenerate x coordinates=far-from-origin
- validity=non-manifold-degenerate x coordinates=scale-mismatch
- validity=non-manifold-degenerate x coordinates=full-mantissa
- validity=clean-manifold x operation=short-chain
- validity=clean-manifold x operation=deep-chain
- validity=clean-manifold x operation=n-ary
- validity=multi-component x operation=short-chain
- validity=multi-component x operation=deep-chain
- validity=multi-component x operation=n-ary
- validity=self-intersecting x operation=short-chain
- validity=self-intersecting x operation=deep-chain
- validity=self-intersecting x operation=n-ary
- validity=open-far x operation=binary
- validity=open-far x operation=short-chain
- validity=open-far x operation=deep-chain
- validity=open-far x operation=n-ary
- validity=open-crossed x operation=binary
- validity=open-crossed x operation=short-chain
- validity=open-crossed x operation=deep-chain
- validity=open-crossed x operation=n-ary
- validity=non-manifold-degenerate x operation=short-chain
- validity=non-manifold-degenerate x operation=deep-chain
- validity=non-manifold-degenerate x operation=n-ary
- contact=generic-transverse x density=sparse
- contact=exact-coplanar x density=sparse
- contact=exact-coplanar x density=moderate
- contact=exact-coplanar x density=dense-local
- contact=exact-coplanar x density=face-amplified
- contact=exact-touch-pinch x density=sparse
- contact=exact-touch-pinch x density=moderate
- contact=exact-touch-pinch x density=dense-local
- contact=exact-touch-pinch x density=face-amplified
- contact=near-coincident x density=sparse
- contact=near-coincident x density=moderate
- contact=near-coincident x density=dense-local
- contact=near-coincident x density=face-amplified
- contact=disjoint-contained x density=dense-local
- contact=disjoint-contained x density=face-amplified
- contact=exact-coplanar x combinatorial=high-valence-hub
- contact=exact-touch-pinch x combinatorial=normal
- contact=exact-touch-pinch x combinatorial=high-valence-hub
- contact=exact-touch-pinch x combinatorial=large-planar-patch
- contact=near-coincident x combinatorial=large-planar-patch
- contact=disjoint-contained x combinatorial=high-valence-hub
- contact=generic-transverse x rounding=micro-cluster-prone
- contact=exact-coplanar x rounding=well-shaped
- contact=exact-coplanar x rounding=sliver-rich
- contact=exact-coplanar x rounding=micro-cluster-prone
- contact=exact-touch-pinch x rounding=well-shaped
- contact=exact-touch-pinch x rounding=sliver-rich
- contact=exact-touch-pinch x rounding=micro-cluster-prone
- contact=near-coincident x rounding=well-shaped
- contact=near-coincident x rounding=sliver-rich
- contact=near-coincident x rounding=micro-cluster-prone
- contact=disjoint-contained x rounding=micro-cluster-prone
- contact=generic-transverse x coordinates=unit-origin
- contact=generic-transverse x coordinates=far-from-origin
- contact=generic-transverse x coordinates=scale-mismatch
- contact=generic-transverse x coordinates=full-mantissa
- contact=exact-coplanar x coordinates=unit-origin
- contact=exact-coplanar x coordinates=far-from-origin
- contact=exact-coplanar x coordinates=scale-mismatch
- contact=exact-coplanar x coordinates=full-mantissa
- contact=exact-touch-pinch x coordinates=unit-origin
- contact=exact-touch-pinch x coordinates=far-from-origin
- contact=exact-touch-pinch x coordinates=scale-mismatch
- contact=exact-touch-pinch x coordinates=full-mantissa
- contact=near-coincident x coordinates=unit-origin
- contact=near-coincident x coordinates=far-from-origin
- contact=near-coincident x coordinates=scale-mismatch
- contact=near-coincident x coordinates=full-mantissa
- contact=disjoint-contained x coordinates=unit-origin
- contact=disjoint-contained x coordinates=far-from-origin
- contact=disjoint-contained x coordinates=scale-mismatch
- contact=disjoint-contained x coordinates=full-mantissa
- contact=generic-transverse x operation=short-chain
- contact=generic-transverse x operation=deep-chain
- contact=generic-transverse x operation=n-ary
- contact=exact-coplanar x operation=short-chain
- contact=exact-coplanar x operation=deep-chain
- contact=exact-coplanar x operation=n-ary
- contact=exact-touch-pinch x operation=binary
- contact=exact-touch-pinch x operation=short-chain
- contact=exact-touch-pinch x operation=deep-chain
- contact=exact-touch-pinch x operation=n-ary
- contact=near-coincident x operation=short-chain
- contact=near-coincident x operation=deep-chain
- contact=near-coincident x operation=n-ary
- contact=disjoint-contained x operation=short-chain
- contact=disjoint-contained x operation=deep-chain
- contact=disjoint-contained x operation=n-ary
- density=sparse x combinatorial=high-valence-hub
- density=sparse x combinatorial=large-planar-patch
- density=moderate x combinatorial=high-valence-hub
- density=sparse x rounding=micro-cluster-prone
- density=moderate x rounding=micro-cluster-prone
- density=dense-local x rounding=micro-cluster-prone
- density=face-amplified x rounding=micro-cluster-prone
- density=sparse x coordinates=unit-origin
- density=sparse x coordinates=far-from-origin
- density=sparse x coordinates=scale-mismatch
- density=sparse x coordinates=full-mantissa
- density=moderate x coordinates=unit-origin
- density=moderate x coordinates=far-from-origin
- density=moderate x coordinates=scale-mismatch
- density=moderate x coordinates=full-mantissa
- density=dense-local x coordinates=unit-origin
- density=dense-local x coordinates=far-from-origin
- density=dense-local x coordinates=scale-mismatch
- density=dense-local x coordinates=full-mantissa
- density=face-amplified x coordinates=unit-origin
- density=face-amplified x coordinates=far-from-origin
- density=face-amplified x coordinates=scale-mismatch
- density=face-amplified x coordinates=full-mantissa
- density=sparse x operation=short-chain
- density=sparse x operation=deep-chain
- density=sparse x operation=n-ary
- density=moderate x operation=short-chain
- density=moderate x operation=deep-chain
- density=moderate x operation=n-ary
- density=dense-local x operation=short-chain
- density=dense-local x operation=deep-chain
- density=dense-local x operation=n-ary
- density=face-amplified x operation=short-chain
- density=face-amplified x operation=deep-chain
- density=face-amplified x operation=n-ary
- combinatorial=normal x rounding=micro-cluster-prone
- combinatorial=high-valence-hub x rounding=micro-cluster-prone
- combinatorial=large-planar-patch x rounding=micro-cluster-prone
- combinatorial=normal x coordinates=unit-origin
- combinatorial=normal x coordinates=far-from-origin
- combinatorial=normal x coordinates=scale-mismatch
- combinatorial=normal x coordinates=full-mantissa
- combinatorial=high-valence-hub x coordinates=unit-origin
- combinatorial=high-valence-hub x coordinates=far-from-origin
- combinatorial=high-valence-hub x coordinates=scale-mismatch
- combinatorial=high-valence-hub x coordinates=full-mantissa
- combinatorial=large-planar-patch x coordinates=unit-origin
- combinatorial=large-planar-patch x coordinates=far-from-origin
- combinatorial=large-planar-patch x coordinates=scale-mismatch
- combinatorial=large-planar-patch x coordinates=full-mantissa
- combinatorial=normal x operation=short-chain
- combinatorial=normal x operation=deep-chain
- combinatorial=normal x operation=n-ary
- combinatorial=high-valence-hub x operation=short-chain
- combinatorial=high-valence-hub x operation=deep-chain
- combinatorial=high-valence-hub x operation=n-ary
- combinatorial=large-planar-patch x operation=short-chain
- combinatorial=large-planar-patch x operation=deep-chain
- combinatorial=large-planar-patch x operation=n-ary
- rounding=well-shaped x coordinates=unit-origin
- rounding=well-shaped x coordinates=far-from-origin
- rounding=well-shaped x coordinates=scale-mismatch
- rounding=well-shaped x coordinates=full-mantissa
- rounding=sliver-rich x coordinates=unit-origin
- rounding=sliver-rich x coordinates=far-from-origin
- rounding=sliver-rich x coordinates=scale-mismatch
- rounding=sliver-rich x coordinates=full-mantissa
- rounding=micro-cluster-prone x coordinates=unit-origin
- rounding=micro-cluster-prone x coordinates=far-from-origin
- rounding=micro-cluster-prone x coordinates=scale-mismatch
- rounding=micro-cluster-prone x coordinates=full-mantissa
- rounding=well-shaped x operation=short-chain
- rounding=well-shaped x operation=deep-chain
- rounding=well-shaped x operation=n-ary
- rounding=sliver-rich x operation=short-chain
- rounding=sliver-rich x operation=deep-chain
- rounding=sliver-rich x operation=n-ary
- rounding=micro-cluster-prone x operation=binary
- rounding=micro-cluster-prone x operation=short-chain
- rounding=micro-cluster-prone x operation=deep-chain
- rounding=micro-cluster-prone x operation=n-ary
- coordinates=unit-origin x operation=binary
- coordinates=unit-origin x operation=short-chain
- coordinates=unit-origin x operation=deep-chain
- coordinates=unit-origin x operation=n-ary
- coordinates=far-from-origin x operation=binary
- coordinates=far-from-origin x operation=short-chain
- coordinates=far-from-origin x operation=deep-chain
- coordinates=far-from-origin x operation=n-ary
- coordinates=scale-mismatch x operation=binary
- coordinates=scale-mismatch x operation=short-chain
- coordinates=scale-mismatch x operation=deep-chain
- coordinates=scale-mismatch x operation=n-ary
- coordinates=full-mantissa x operation=binary
- coordinates=full-mantissa x operation=short-chain
- coordinates=full-mantissa x operation=deep-chain
- coordinates=full-mantissa x operation=n-ary

</details>
