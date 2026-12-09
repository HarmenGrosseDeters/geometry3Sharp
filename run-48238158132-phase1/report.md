### Coverage

1342 cases, methods cgal_epeck, manifold, ours; strata from the row's features, the feature table or the row itself ("unknown": none decides).

| axis | populated / strata | cases per stratum | under-sampled (< 30) | empty | unknown |
|---|---|---|---|---|---|
| scale | 4 / 4 | small 384, medium 814, large 120, asymmetric 24 | asymmetric | – | 0 |
| validity | 4 / 6 | clean-manifold 903, multi-component 328, self-intersecting 1, non-manifold-degenerate 4 | self-intersecting, non-manifold-degenerate | open-far, open-crossed | 106 |
| contact | 4 / 5 | generic-transverse 921, exact-coplanar 76, near-coincident 60, disjoint-contained 179 | – | exact-touch-pinch | 106 |
| density | 4 / 4 | sparse 114, moderate 132, dense-local 173, face-amplified 817 | – | – | 106 |
| combinatorial | 3 / 3 | normal 660, high-valence-hub 12, large-planar-patch 564 | high-valence-hub | – | 106 |
| rounding | 2 / 3 | well-shaped 160, sliver-rich 1076 | – | micro-cluster-prone | 106 |
| coordinates | 2 / 4 | unit-origin 94, full-mantissa 1142 | – | far-from-origin, scale-mismatch | 106 |
| operation | 2 / 4 | binary 1236, short-chain 106 | – | deep-chain, n-ary | 0 |

2-way coverage: 206 of 473 cells have a case (44 %); 267 blind spots.

Worst stratum for ours: contact = exact-coplanar: clean 87.7 %, broken or failed 12.3 % of 228 operations.

### Outcomes per stratum

| axis | stratum | method | cases | operations | rejected | failed | clean | degenerate-only | broken | clean (95 % Wilson) | max identity error | removed components | effort-limit hits |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 94 | 282 | 0 | 8 | 137 | 27 | 110 | 43-54 % | 5.3e-12 | – | – |
| scale | small | manifold | 382 | 1146 | 0 | 0 | 886 | 229 | 31 | 75-80 % | 3.1e-14 | – | – |
| scale | small | ours | 384 | 1152 | 0 | 0 | 1137 | 0 | 15 | 98-99 % | 9.4e-06 | 9 | 0 |
| scale | medium | cgal_epeck | 235 | 677 | 8 | 26 | 400 | 86 | 157 | 56-63 % | 3.9e-12 | – | – |
| scale | medium | manifold | 714 | 2142 | 0 | 0 | 1294 | 814 | 34 | 58-62 % | 3.6e-10 | – | – |
| scale | medium | ours | 814 | 2442 | 0 | 0 | 2393 | 1 | 48 | 97-98 % | 5.2e-07 | 5402 | 3 |
| scale | large | cgal_epeck | 5 | 9 | 3 | 0 | 4 | 2 | 0 | 30-90 % | 1.3e-14 | – | – |
| scale | large | manifold | 117 | 351 | 0 | 0 | 79 | 272 | 0 | 18-27 % | 3.0e-08 | – | – |
| scale | large | ours | 120 | 360 | 0 | 0 | 357 | 0 | 3 | 98-100 % | 2.8e-10 | 102 | 0 |
| scale | asymmetric | cgal_epeck | 4 | 12 | 0 | 0 | 5 | 4 | 3 | 19-68 % | 4.1e-15 | – | – |
| scale | asymmetric | manifold | 23 | 69 | 0 | 0 | 57 | 12 | 0 | 72-90 % | 3.3e-14 | – | – |
| scale | asymmetric | ours | 24 | 72 | 0 | 0 | 71 | 0 | 1 | 93-100 % | 2.4e-11 | 4 | 0 |
| validity | clean-manifold | cgal_epeck | 190 | 570 | 0 | 16 | 307 | 76 | 171 | 50-58 % | 2.9e-14 | – | – |
| validity | clean-manifold | manifold | 903 | 2709 | 0 | 0 | 1677 | 978 | 54 | 60-64 % | 5.0e-13 | – | – |
| validity | clean-manifold | ours | 903 | 2709 | 0 | 0 | 2686 | 0 | 23 | 99-99 % | 9.4e-06 | 0 | 0 |
| validity | multi-component | cgal_epeck | 46 | 138 | 0 | 4 | 87 | 19 | 28 | 55-71 % | 2.1e-13 | – | – |
| validity | multi-component | manifold | 328 | 984 | 0 | 0 | 629 | 344 | 11 | 61-67 % | 5.4e-13 | – | – |
| validity | multi-component | ours | 328 | 984 | 0 | 0 | 978 | 1 | 5 | 99-100 % | 5.2e-07 | 0 | 0 |
| validity | self-intersecting | manifold | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 44-100 % | 6.0e-15 | – | – |
| validity | self-intersecting | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 44-100 % | 4.2e-15 | 0 | 0 |
| validity | non-manifold-degenerate | manifold | 4 | 12 | 0 | 0 | 7 | 5 | 0 | 32-81 % | 3.0e-08 | – | – |
| validity | non-manifold-degenerate | ours | 4 | 12 | 0 | 0 | 12 | 0 | 0 | 76-100 % | 2.8e-11 | 0 | 0 |
| validity | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| validity | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| contact | generic-transverse | cgal_epeck | 87 | 261 | 0 | 0 | 210 | 51 | 0 | 75-85 % | 2.9e-14 | – | – |
| contact | generic-transverse | manifold | 921 | 2763 | 0 | 0 | 1522 | 1241 | 0 | 53-57 % | 3.0e-08 | – | – |
| contact | generic-transverse | ours | 921 | 2763 | 0 | 0 | 2763 | 0 | 0 | 100-100 % | 7.1e-09 | 0 | 0 |
| contact | exact-coplanar | cgal_epeck | 76 | 228 | 0 | 11 | 145 | 40 | 32 | 57-70 % | 2.1e-13 | – | – |
| contact | exact-coplanar | manifold | 76 | 228 | 0 | 0 | 138 | 60 | 30 | 54-67 % | 5.5e-14 | – | – |
| contact | exact-coplanar | ours | 76 | 228 | 0 | 0 | 200 | 0 | 28 | 83-91 % | 9.4e-06 | 0 | 0 |
| contact | near-coincident | cgal_epeck | 60 | 180 | 0 | 9 | 0 | 4 | 167 | 0-2 % | 1.5e-14 | – | – |
| contact | near-coincident | manifold | 60 | 180 | 0 | 0 | 139 | 6 | 35 | 71-83 % | 2.4e-13 | – | – |
| contact | near-coincident | ours | 60 | 180 | 0 | 0 | 179 | 1 | 0 | 97-100 % | 5.0e-08 | 0 | 0 |
| contact | disjoint-contained | cgal_epeck | 13 | 39 | 0 | 0 | 39 | 0 | 0 | 91-100 % | 7.7e-15 | – | – |
| contact | disjoint-contained | manifold | 179 | 537 | 0 | 0 | 517 | 20 | 0 | 94-98 % | 5.0e-13 | – | – |
| contact | disjoint-contained | ours | 179 | 537 | 0 | 0 | 537 | 0 | 0 | 99-100 % | 2.8e-13 | 0 | 0 |
| contact | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| contact | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| density | sparse | cgal_epeck | 28 | 84 | 0 | 0 | 72 | 6 | 6 | 77-92 % | 1.2e-14 | – | – |
| density | sparse | manifold | 114 | 342 | 0 | 0 | 316 | 21 | 5 | 89-95 % | 5.0e-13 | – | – |
| density | sparse | ours | 114 | 342 | 0 | 0 | 338 | 0 | 4 | 97-100 % | 1.3e-08 | 0 | 0 |
| density | moderate | cgal_epeck | 17 | 51 | 0 | 0 | 50 | 0 | 1 | 90-100 % | 1.4e-14 | – | – |
| density | moderate | manifold | 132 | 396 | 0 | 0 | 353 | 42 | 1 | 86-92 % | 1.0e-13 | – | – |
| density | moderate | ours | 132 | 396 | 0 | 0 | 395 | 0 | 1 | 99-100 % | 9.8e-14 | 0 | 0 |
| density | dense-local | cgal_epeck | 67 | 201 | 0 | 9 | 55 | 22 | 115 | 22-34 % | 2.1e-13 | – | – |
| density | dense-local | manifold | 173 | 519 | 0 | 0 | 358 | 129 | 32 | 65-73 % | 5.3e-14 | – | – |
| density | dense-local | ours | 173 | 519 | 0 | 0 | 506 | 0 | 13 | 96-99 % | 9.4e-06 | 0 | 0 |
| density | face-amplified | cgal_epeck | 124 | 372 | 0 | 11 | 217 | 67 | 77 | 53-63 % | 2.9e-14 | – | – |
| density | face-amplified | manifold | 817 | 2451 | 0 | 0 | 1289 | 1135 | 27 | 51-55 % | 3.0e-08 | – | – |
| density | face-amplified | ours | 817 | 2451 | 0 | 0 | 2440 | 1 | 10 | 99-100 % | 5.0e-08 | 0 | 0 |
| density | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| density | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| combinatorial | normal | cgal_epeck | 111 | 333 | 0 | 5 | 219 | 46 | 63 | 61-71 % | 2.1e-13 | – | – |
| combinatorial | normal | manifold | 660 | 1980 | 0 | 0 | 1343 | 611 | 26 | 66-70 % | 3.6e-10 | – | – |
| combinatorial | normal | ours | 660 | 1980 | 0 | 0 | 1965 | 0 | 15 | 99-100 % | 9.4e-06 | 0 | 0 |
| combinatorial | high-valence-hub | cgal_epeck | 2 | 6 | 0 | 0 | 3 | 0 | 3 | 19-81 % | 6.2e-15 | – | – |
| combinatorial | high-valence-hub | manifold | 12 | 36 | 0 | 0 | 18 | 17 | 1 | 34-66 % | 5.0e-13 | – | – |
| combinatorial | high-valence-hub | ours | 12 | 36 | 0 | 0 | 36 | 0 | 0 | 90-100 % | 3.7e-11 | 0 | 0 |
| combinatorial | large-planar-patch | cgal_epeck | 123 | 369 | 0 | 15 | 172 | 49 | 133 | 42-52 % | 2.9e-14 | – | – |
| combinatorial | large-planar-patch | manifold | 564 | 1692 | 0 | 0 | 955 | 699 | 38 | 54-59 % | 3.0e-08 | – | – |
| combinatorial | large-planar-patch | ours | 564 | 1692 | 0 | 0 | 1678 | 1 | 13 | 99-100 % | 5.2e-07 | 0 | 0 |
| combinatorial | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| combinatorial | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| rounding | well-shaped | cgal_epeck | 48 | 144 | 0 | 7 | 54 | 21 | 62 | 30-46 % | 2.0e-14 | – | – |
| rounding | well-shaped | manifold | 160 | 480 | 0 | 0 | 270 | 186 | 24 | 52-61 % | 6.4e-14 | – | – |
| rounding | well-shaped | ours | 160 | 480 | 0 | 0 | 467 | 0 | 13 | 95-98 % | 9.4e-06 | 0 | 0 |
| rounding | sliver-rich | cgal_epeck | 188 | 564 | 0 | 13 | 340 | 74 | 137 | 56-64 % | 2.1e-13 | – | – |
| rounding | sliver-rich | manifold | 1076 | 3228 | 0 | 0 | 2046 | 1141 | 41 | 62-65 % | 3.0e-08 | – | – |
| rounding | sliver-rich | ours | 1076 | 3228 | 0 | 0 | 3212 | 1 | 15 | 99-100 % | 5.0e-08 | 0 | 0 |
| rounding | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| rounding | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| coordinates | unit-origin | cgal_epeck | 94 | 282 | 0 | 15 | 95 | 33 | 139 | 28-39 % | 2.1e-13 | – | – |
| coordinates | unit-origin | manifold | 94 | 282 | 0 | 0 | 179 | 55 | 48 | 58-69 % | 2.4e-13 | – | – |
| coordinates | unit-origin | ours | 94 | 282 | 0 | 0 | 257 | 0 | 25 | 87-94 % | 5.2e-07 | 0 | 0 |
| coordinates | full-mantissa | cgal_epeck | 142 | 426 | 0 | 5 | 299 | 62 | 60 | 66-74 % | 2.9e-14 | – | – |
| coordinates | full-mantissa | manifold | 1142 | 3426 | 0 | 0 | 2137 | 1272 | 17 | 61-64 % | 3.0e-08 | – | – |
| coordinates | full-mantissa | ours | 1142 | 3426 | 0 | 0 | 3422 | 1 | 3 | 100-100 % | 9.4e-06 | 0 | 0 |
| coordinates | unknown | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| coordinates | unknown | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |
| operation | binary | cgal_epeck | 236 | 708 | 0 | 20 | 394 | 95 | 199 | 52-59 % | 2.1e-13 | – | – |
| operation | binary | manifold | 1236 | 3708 | 0 | 0 | 2316 | 1327 | 65 | 61-64 % | 3.0e-08 | – | – |
| operation | binary | ours | 1236 | 3708 | 0 | 0 | 3679 | 1 | 28 | 99-99 % | 9.4e-06 | 0 | 0 |
| operation | short-chain | cgal_epeck | 102 | 272 | 11 | 14 | 152 | 24 | 71 | 52-64 % | 5.3e-12 | – | – |
| operation | short-chain | ours | 106 | 318 | 0 | 0 | 279 | 0 | 39 | 84-91 % | 5.6e-10 | 5517 | 3 |

### Timing on the shared subset

Per stratum: operations that all of cgal_epeck, manifold, ours solved (clean or degenerate-only). Ratios are per operation, method over ours. PAR-2 over the whole stratum (an operation not solved counts 2 x 300 s).

| axis | stratum | method | shared / operations | median ms | p90 ms | max ms | > 5 s | > 20 s | shifted geomean ms | ratio median | ratio geomean | ratio p90 | PAR-2 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 160 / 276 | 19 | 362 | 1355 | 0 | 0 | 37 | 0.26 | 0.28 | 0.96 | 250.1 |
| scale | small | manifold | 160 / 276 | 18 | 64 | 159 | 0 | 0 | 21 | 0.19 | 0.19 | 0.36 | 67.4 |
| scale | small | ours | 160 / 276 | 88 | 376 | 1148 | 0 | 0 | 104 | 1.00 | 1.00 | 1.00 | 30.8 |
| scale | medium | cgal_epeck | 313 / 417 | 53 | 226 | 4416 | 0 | 0 | 64 | 0.24 | 0.25 | 0.60 | 149.8 |
| scale | medium | manifold | 313 / 417 | 39 | 95 | 334 | 0 | 0 | 44 | 0.18 | 0.18 | 0.30 | 49.0 |
| scale | medium | ours | 313 / 417 | 210 | 544 | 3216 | 0 | 0 | 239 | 1.00 | 1.00 | 1.00 | 20.8 |
| scale | large | cgal_epeck | 6 / 6 | 199 | 283 | 283 | 0 | 0 | 193 | 0.38 | 0.41 | 0.59 | 0.2 |
| scale | large | manifold | 6 / 6 | 124 | 166 | 166 | 0 | 0 | 123 | 0.24 | 0.26 | 0.36 | 0.1 |
| scale | large | ours | 6 / 6 | 496 | 722 | 722 | 0 | 0 | 473 | 1.00 | 1.00 | 1.00 | 0.5 |
| scale | asymmetric | cgal_epeck | 9 / 9 | 115 | 310 | 310 | 0 | 0 | 150 | 0.33 | 0.35 | 1.11 | 0.2 |
| scale | asymmetric | manifold | 9 / 9 | 52 | 114 | 114 | 0 | 0 | 66 | 0.15 | 0.15 | 0.33 | 0.1 |
| scale | asymmetric | ours | 9 / 9 | 502 | 892 | 892 | 0 | 0 | 431 | 1.00 | 1.00 | 1.00 | 0.5 |
| validity | clean-manifold | cgal_epeck | 382 / 570 | 41 | 283 | 2005 | 0 | 0 | 52 | 0.24 | 0.25 | 0.76 | 196.9 |
| validity | clean-manifold | manifold | 382 / 570 | 34 | 90 | 334 | 0 | 0 | 35 | 0.19 | 0.19 | 0.33 | 56.9 |
| validity | clean-manifold | ours | 382 / 570 | 186 | 533 | 2655 | 0 | 0 | 180 | 1.00 | 1.00 | 1.00 | 24.7 |
| validity | multi-component | cgal_epeck | 106 / 138 | 56 | 343 | 4416 | 0 | 0 | 71 | 0.27 | 0.31 | 0.97 | 139.3 |
| validity | multi-component | manifold | 106 / 138 | 35 | 88 | 178 | 0 | 0 | 37 | 0.17 | 0.17 | 0.28 | 47.9 |
| validity | multi-component | ours | 106 / 138 | 200 | 570 | 3216 | 0 | 0 | 212 | 1.00 | 1.00 | 1.00 | 22.3 |
| contact | generic-transverse | cgal_epeck | 261 / 261 | 62 | 188 | 496 | 0 | 0 | 57 | 0.24 | 0.24 | 0.59 | 0.1 |
| contact | generic-transverse | manifold | 261 / 261 | 40 | 112 | 334 | 0 | 0 | 42 | 0.18 | 0.19 | 0.35 | 0.1 |
| contact | generic-transverse | ours | 261 / 261 | 235 | 525 | 892 | 0 | 0 | 210 | 1.00 | 1.00 | 1.00 | 0.3 |
| contact | exact-coplanar | cgal_epeck | 184 / 228 | 35 | 444 | 4416 | 0 | 0 | 56 | 0.26 | 0.29 | 0.94 | 113.3 |
| contact | exact-coplanar | manifold | 184 / 228 | 31 | 69 | 245 | 0 | 0 | 30 | 0.19 | 0.18 | 0.31 | 79.0 |
| contact | exact-coplanar | ours | 184 / 228 | 146 | 591 | 3216 | 0 | 0 | 162 | 1.00 | 1.00 | 1.00 | 74.0 |
| contact | near-coincident | cgal_epeck | 4 / 180 | 430 | 3054 | 3054 | 0 | 0 | 401 | 0.55 | 0.56 | 0.97 | 586.7 |
| contact | near-coincident | manifold | 4 / 180 | 48 | 178 | 178 | 0 | 0 | 57 | 0.06 | 0.08 | 0.19 | 116.7 |
| contact | near-coincident | ours | 4 / 180 | 790 | 3156 | 3156 | 0 | 0 | 697 | 1.00 | 1.00 | 1.00 | 1.2 |
| contact | disjoint-contained | cgal_epeck | 39 / 39 | 51 | 93 | 128 | 0 | 0 | 36 | 0.22 | 0.23 | 0.48 | 0.0 |
| contact | disjoint-contained | manifold | 39 / 39 | 23 | 43 | 52 | 0 | 0 | 22 | 0.15 | 0.15 | 0.25 | 0.0 |
| contact | disjoint-contained | ours | 39 / 39 | 145 | 396 | 735 | 0 | 0 | 141 | 1.00 | 1.00 | 1.00 | 0.2 |
| density | sparse | cgal_epeck | 77 / 84 | 27 | 124 | 608 | 0 | 0 | 33 | 0.24 | 0.24 | 0.46 | 42.9 |
| density | sparse | manifold | 77 / 84 | 23 | 50 | 75 | 0 | 0 | 24 | 0.19 | 0.19 | 0.36 | 35.7 |
| density | sparse | ours | 77 / 84 | 114 | 511 | 1063 | 0 | 0 | 123 | 1.00 | 1.00 | 1.00 | 28.8 |
| density | moderate | cgal_epeck | 50 / 51 | 16 | 80 | 93 | 0 | 0 | 20 | 0.16 | 0.17 | 0.47 | 11.8 |
| density | moderate | manifold | 50 / 51 | 20 | 42 | 52 | 0 | 0 | 18 | 0.18 | 0.18 | 0.28 | 11.8 |
| density | moderate | ours | 50 / 51 | 98 | 268 | 396 | 0 | 0 | 94 | 1.00 | 1.00 | 1.00 | 11.9 |
| density | dense-local | cgal_epeck | 77 / 201 | 33 | 323 | 4416 | 0 | 0 | 47 | 0.19 | 0.22 | 0.81 | 370.2 |
| density | dense-local | manifold | 77 / 201 | 27 | 85 | 245 | 0 | 0 | 31 | 0.17 | 0.16 | 0.26 | 95.6 |
| density | dense-local | ours | 77 / 201 | 159 | 566 | 3216 | 0 | 0 | 180 | 1.00 | 1.00 | 1.00 | 39.4 |
| density | face-amplified | cgal_epeck | 284 / 372 | 71 | 346 | 3054 | 0 | 0 | 77 | 0.27 | 0.30 | 0.91 | 142.1 |
| density | face-amplified | manifold | 284 / 372 | 43 | 114 | 334 | 0 | 0 | 46 | 0.19 | 0.19 | 0.34 | 43.6 |
| density | face-amplified | ours | 284 / 372 | 256 | 571 | 3156 | 0 | 0 | 236 | 1.00 | 1.00 | 1.00 | 16.7 |
| combinatorial | normal | cgal_epeck | 264 / 333 | 30 | 164 | 4416 | 0 | 0 | 40 | 0.23 | 0.23 | 0.53 | 122.6 |
| combinatorial | normal | manifold | 264 / 333 | 28 | 88 | 245 | 0 | 0 | 30 | 0.19 | 0.19 | 0.34 | 46.9 |
| combinatorial | normal | ours | 264 / 333 | 149 | 494 | 3216 | 0 | 0 | 148 | 1.00 | 1.00 | 1.00 | 27.3 |
| combinatorial | high-valence-hub | cgal_epeck | 3 / 6 | 165 | 165 | 165 | 0 | 0 | 153 | 0.28 | 0.27 | 0.29 | 300.1 |
| combinatorial | high-valence-hub | manifold | 3 / 6 | 114 | 118 | 118 | 0 | 0 | 107 | 0.20 | 0.19 | 0.20 | 100.1 |
| combinatorial | high-valence-hub | ours | 3 / 6 | 592 | 689 | 689 | 0 | 0 | 570 | 1.00 | 1.00 | 1.00 | 5.4 |
| combinatorial | large-planar-patch | cgal_epeck | 221 / 369 | 63 | 428 | 3054 | 0 | 0 | 80 | 0.27 | 0.30 | 0.96 | 240.8 |
| combinatorial | large-planar-patch | manifold | 221 / 369 | 39 | 81 | 334 | 0 | 0 | 43 | 0.17 | 0.17 | 0.28 | 61.8 |
| combinatorial | large-planar-patch | ours | 221 / 369 | 225 | 563 | 3156 | 0 | 0 | 241 | 1.00 | 1.00 | 1.00 | 21.8 |
| rounding | well-shaped | cgal_epeck | 74 / 144 | 36 | 439 | 1102 | 0 | 0 | 56 | 0.30 | 0.31 | 0.81 | 287.6 |
| rounding | well-shaped | manifold | 74 / 144 | 28 | 74 | 245 | 0 | 0 | 31 | 0.19 | 0.19 | 0.34 | 100.0 |
| rounding | well-shaped | ours | 74 / 144 | 148 | 544 | 2655 | 0 | 0 | 158 | 1.00 | 1.00 | 1.00 | 54.7 |
| rounding | sliver-rich | cgal_epeck | 414 / 564 | 48 | 247 | 4416 | 0 | 0 | 55 | 0.24 | 0.25 | 0.76 | 159.7 |
| rounding | sliver-rich | manifold | 414 / 564 | 35 | 91 | 334 | 0 | 0 | 37 | 0.18 | 0.18 | 0.32 | 43.7 |
| rounding | sliver-rich | ours | 414 / 564 | 194 | 533 | 3216 | 0 | 0 | 192 | 1.00 | 1.00 | 1.00 | 16.5 |
| coordinates | unit-origin | cgal_epeck | 127 / 282 | 35 | 598 | 4416 | 0 | 0 | 63 | 0.27 | 0.31 | 0.91 | 327.8 |
| coordinates | unit-origin | manifold | 127 / 282 | 31 | 71 | 245 | 0 | 0 | 31 | 0.19 | 0.17 | 0.32 | 102.2 |
| coordinates | unit-origin | ours | 127 / 282 | 148 | 1008 | 3216 | 0 | 0 | 177 | 1.00 | 1.00 | 1.00 | 53.8 |
| coordinates | full-mantissa | cgal_epeck | 361 / 426 | 53 | 216 | 3054 | 0 | 0 | 53 | 0.24 | 0.25 | 0.71 | 91.6 |
| coordinates | full-mantissa | manifold | 361 / 426 | 36 | 92 | 334 | 0 | 0 | 37 | 0.18 | 0.19 | 0.33 | 24.0 |
| coordinates | full-mantissa | ours | 361 / 426 | 203 | 502 | 3156 | 0 | 0 | 190 | 1.00 | 1.00 | 1.00 | 4.7 |
| operation | binary | cgal_epeck | 488 / 708 | 46 | 291 | 4416 | 0 | 0 | 56 | 0.25 | 0.26 | 0.79 | 185.7 |
| operation | binary | manifold | 488 / 708 | 34 | 90 | 334 | 0 | 0 | 36 | 0.19 | 0.18 | 0.33 | 55.1 |
| operation | binary | ours | 488 / 708 | 190 | 533 | 3216 | 0 | 0 | 187 | 1.00 | 1.00 | 1.00 | 24.2 |

<details><summary>2-way blind spots (267)</summary>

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
- scale=small x rounding=micro-cluster-prone
- scale=medium x rounding=micro-cluster-prone
- scale=large x rounding=micro-cluster-prone
- scale=asymmetric x rounding=micro-cluster-prone
- scale=small x coordinates=far-from-origin
- scale=small x coordinates=scale-mismatch
- scale=medium x coordinates=far-from-origin
- scale=medium x coordinates=scale-mismatch
- scale=large x coordinates=unit-origin
- scale=large x coordinates=far-from-origin
- scale=large x coordinates=scale-mismatch
- scale=asymmetric x coordinates=unit-origin
- scale=asymmetric x coordinates=far-from-origin
- scale=asymmetric x coordinates=scale-mismatch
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
- validity=non-manifold-degenerate x density=dense-local
- validity=self-intersecting x combinatorial=normal
- validity=self-intersecting x combinatorial=high-valence-hub
- validity=open-far x combinatorial=normal
- validity=open-far x combinatorial=high-valence-hub
- validity=open-far x combinatorial=large-planar-patch
- validity=open-crossed x combinatorial=normal
- validity=open-crossed x combinatorial=high-valence-hub
- validity=open-crossed x combinatorial=large-planar-patch
- validity=non-manifold-degenerate x combinatorial=high-valence-hub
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
- validity=clean-manifold x coordinates=far-from-origin
- validity=clean-manifold x coordinates=scale-mismatch
- validity=multi-component x coordinates=far-from-origin
- validity=multi-component x coordinates=scale-mismatch
- validity=self-intersecting x coordinates=unit-origin
- validity=self-intersecting x coordinates=far-from-origin
- validity=self-intersecting x coordinates=scale-mismatch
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
- contact=exact-touch-pinch x density=sparse
- contact=exact-touch-pinch x density=moderate
- contact=exact-touch-pinch x density=dense-local
- contact=exact-touch-pinch x density=face-amplified
- contact=near-coincident x density=sparse
- contact=near-coincident x density=moderate
- contact=disjoint-contained x density=dense-local
- contact=disjoint-contained x density=face-amplified
- contact=exact-coplanar x combinatorial=high-valence-hub
- contact=exact-touch-pinch x combinatorial=normal
- contact=exact-touch-pinch x combinatorial=high-valence-hub
- contact=exact-touch-pinch x combinatorial=large-planar-patch
- contact=disjoint-contained x combinatorial=high-valence-hub
- contact=generic-transverse x rounding=micro-cluster-prone
- contact=exact-coplanar x rounding=micro-cluster-prone
- contact=exact-touch-pinch x rounding=well-shaped
- contact=exact-touch-pinch x rounding=sliver-rich
- contact=exact-touch-pinch x rounding=micro-cluster-prone
- contact=near-coincident x rounding=micro-cluster-prone
- contact=disjoint-contained x rounding=micro-cluster-prone
- contact=generic-transverse x coordinates=unit-origin
- contact=generic-transverse x coordinates=far-from-origin
- contact=generic-transverse x coordinates=scale-mismatch
- contact=exact-coplanar x coordinates=far-from-origin
- contact=exact-coplanar x coordinates=scale-mismatch
- contact=exact-touch-pinch x coordinates=unit-origin
- contact=exact-touch-pinch x coordinates=far-from-origin
- contact=exact-touch-pinch x coordinates=scale-mismatch
- contact=exact-touch-pinch x coordinates=full-mantissa
- contact=near-coincident x coordinates=far-from-origin
- contact=near-coincident x coordinates=scale-mismatch
- contact=disjoint-contained x coordinates=unit-origin
- contact=disjoint-contained x coordinates=far-from-origin
- contact=disjoint-contained x coordinates=scale-mismatch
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
- density=dense-local x combinatorial=high-valence-hub
- density=sparse x rounding=micro-cluster-prone
- density=moderate x rounding=micro-cluster-prone
- density=dense-local x rounding=micro-cluster-prone
- density=face-amplified x rounding=micro-cluster-prone
- density=sparse x coordinates=far-from-origin
- density=sparse x coordinates=scale-mismatch
- density=moderate x coordinates=far-from-origin
- density=moderate x coordinates=scale-mismatch
- density=dense-local x coordinates=far-from-origin
- density=dense-local x coordinates=scale-mismatch
- density=face-amplified x coordinates=far-from-origin
- density=face-amplified x coordinates=scale-mismatch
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
- combinatorial=high-valence-hub x rounding=well-shaped
- combinatorial=high-valence-hub x rounding=micro-cluster-prone
- combinatorial=large-planar-patch x rounding=micro-cluster-prone
- combinatorial=normal x coordinates=far-from-origin
- combinatorial=normal x coordinates=scale-mismatch
- combinatorial=high-valence-hub x coordinates=unit-origin
- combinatorial=high-valence-hub x coordinates=far-from-origin
- combinatorial=high-valence-hub x coordinates=scale-mismatch
- combinatorial=large-planar-patch x coordinates=far-from-origin
- combinatorial=large-planar-patch x coordinates=scale-mismatch
- combinatorial=normal x operation=short-chain
- combinatorial=normal x operation=deep-chain
- combinatorial=normal x operation=n-ary
- combinatorial=high-valence-hub x operation=short-chain
- combinatorial=high-valence-hub x operation=deep-chain
- combinatorial=high-valence-hub x operation=n-ary
- combinatorial=large-planar-patch x operation=short-chain
- combinatorial=large-planar-patch x operation=deep-chain
- combinatorial=large-planar-patch x operation=n-ary
- rounding=well-shaped x coordinates=far-from-origin
- rounding=well-shaped x coordinates=scale-mismatch
- rounding=sliver-rich x coordinates=far-from-origin
- rounding=sliver-rich x coordinates=scale-mismatch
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
- coordinates=full-mantissa x operation=short-chain
- coordinates=full-mantissa x operation=deep-chain
- coordinates=full-mantissa x operation=n-ary

</details>
