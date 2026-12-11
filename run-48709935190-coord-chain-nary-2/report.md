### Coverage

37 cases, methods cgal_epeck, manifold, ours; strata from the row's features, the feature table or the row itself ("unknown": none decides).

| axis | populated / strata | cases per stratum | under-sampled (< 30) | empty | unknown |
|---|---|---|---|---|---|
| scale | 2 / 4 | small 18, asymmetric 12 | small, asymmetric | medium, large | 7 |
| validity | 4 / 6 | clean-manifold 22, self-intersecting 2, open-far 3, open-crossed 3 | clean-manifold, self-intersecting, open-far, open-crossed | multi-component, non-manifold-degenerate | 7 |
| contact | 3 / 5 | generic-transverse 28, exact-coplanar 1, near-coincident 1 | generic-transverse, exact-coplanar, near-coincident | exact-touch-pinch, disjoint-contained | 7 |
| density | 2 / 4 | moderate 17, dense-local 13 | moderate, dense-local | sparse, face-amplified | 7 |
| combinatorial | 3 / 3 | normal 9, high-valence-hub 6, large-planar-patch 15 | normal, high-valence-hub, large-planar-patch | – | 7 |
| rounding | 3 / 3 | well-shaped 22, sliver-rich 2, micro-cluster-prone 6 | well-shaped, sliver-rich, micro-cluster-prone | – | 7 |
| coordinates | 2 / 4 | far-from-origin 5, scale-mismatch 3 | far-from-origin, scale-mismatch | unit-origin, full-mantissa | 29 |
| operation | 4 / 4 | binary 30, short-chain 1, deep-chain 2, n-ary 4 | short-chain, deep-chain, n-ary | – | 0 |

2-way coverage: 109 of 473 cells have a case (23 %); 364 blind spots.

Worst stratum for ours: validity = open-crossed: clean 22.2 %, broken or failed 77.8 % of 9 operations.

### Outcomes per stratum

| axis | stratum | method | cases | operations | rejected | failed | clean | degenerate-only | emptied by rule | broken | clean (95 % Wilson, without the emptied) | max identity error | removed components | effort-limit hits | clean of which pinched |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 18 | 54 | 24 | 0 | 11 | 17 | 0 | 2 | 22-54 % | 7.2e-15 | – | – | 0 |
| scale | small | manifold | 18 | 54 | 18 | 0 | 30 | 0 | 0 | 6 | 68-92 % | 1.0e+00 | – | – | 0 |
| scale | small | ours | 18 | 54 | 0 | 0 | 44 | 0 | 0 | 10 | 69-90 % | 3.0e-08 | 0 | 0 | 0 |
| scale | asymmetric | cgal_epeck | 12 | 36 | 0 | 0 | 11 | 19 | 0 | 6 | 18-47 % | 4.9e-13 | – | – | 0 |
| scale | asymmetric | manifold | 12 | 36 | 0 | 0 | 27 | 9 | 0 | 0 | 59-86 % | 5.8e-13 | – | – | 0 |
| scale | asymmetric | ours | 12 | 36 | 0 | 0 | 35 | 1 | 0 | 0 | 86-100 % | 3.0e-08 | 0 | 1 | 0 |
| scale | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| scale | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| scale | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| validity | clean-manifold | cgal_epeck | 22 | 66 | 0 | 0 | 22 | 36 | 0 | 8 | 23-45 % | 4.9e-13 | – | – | 0 |
| validity | clean-manifold | manifold | 22 | 66 | 0 | 0 | 54 | 9 | 0 | 3 | 71-89 % | 1.0e+00 | – | – | 0 |
| validity | clean-manifold | ours | 22 | 66 | 0 | 0 | 65 | 1 | 0 | 0 | 92-100 % | 3.0e-08 | 0 | 1 | 0 |
| validity | self-intersecting | cgal_epeck | 2 | 6 | 6 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | self-intersecting | manifold | 2 | 6 | 0 | 0 | 3 | 0 | 0 | 3 | 19-81 % | 9.7e-02 | – | – | 0 |
| validity | self-intersecting | ours | 2 | 6 | 0 | 0 | 6 | 0 | 0 | 0 | 61-100 % | 5.2e-16 | 0 | 0 | 0 |
| validity | open-far | cgal_epeck | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-far | manifold | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-far | ours | 3 | 9 | 0 | 0 | 6 | 0 | 0 | 3 | 35-88 % | 1.7e-14 | 0 | 0 | 0 |
| validity | open-crossed | cgal_epeck | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-crossed | manifold | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-crossed | ours | 3 | 9 | 0 | 0 | 2 | 0 | 0 | 7 | 6-55 % | 1.8e-14 | 0 | 0 | 0 |
| validity | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| validity | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| validity | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| contact | generic-transverse | cgal_epeck | 28 | 84 | 18 | 0 | 22 | 36 | 0 | 8 | 23-45 % | 4.9e-13 | – | – | 0 |
| contact | generic-transverse | manifold | 28 | 84 | 18 | 0 | 54 | 9 | 0 | 3 | 71-89 % | 1.0e+00 | – | – | 0 |
| contact | generic-transverse | ours | 28 | 84 | 0 | 0 | 73 | 1 | 0 | 10 | 78-93 % | 3.0e-08 | 0 | 1 | 0 |
| contact | exact-coplanar | cgal_epeck | 1 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| contact | exact-coplanar | manifold | 1 | 3 | 0 | 0 | 1 | 0 | 0 | 2 | 6-79 % | 9.7e-02 | – | – | 0 |
| contact | exact-coplanar | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 1.7e-16 | 0 | 0 | 0 |
| contact | near-coincident | cgal_epeck | 1 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| contact | near-coincident | manifold | 1 | 3 | 0 | 0 | 2 | 0 | 0 | 1 | 21-94 % | 9.7e-02 | – | – | 0 |
| contact | near-coincident | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 5.2e-16 | 0 | 0 | 0 |
| contact | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| contact | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| contact | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| density | moderate | cgal_epeck | 17 | 51 | 24 | 0 | 11 | 16 | 0 | 0 | 25-59 % | 6.6e-15 | – | – | 0 |
| density | moderate | manifold | 17 | 51 | 18 | 0 | 24 | 6 | 0 | 3 | 56-85 % | 9.7e-02 | – | – | 0 |
| density | moderate | ours | 17 | 51 | 0 | 0 | 41 | 0 | 0 | 10 | 68-89 % | 3.0e-08 | 0 | 0 | 0 |
| density | dense-local | cgal_epeck | 13 | 39 | 0 | 0 | 11 | 20 | 0 | 8 | 17-44 % | 4.9e-13 | – | – | 0 |
| density | dense-local | manifold | 13 | 39 | 0 | 0 | 33 | 3 | 0 | 3 | 70-93 % | 1.0e+00 | – | – | 0 |
| density | dense-local | ours | 13 | 39 | 0 | 0 | 38 | 1 | 0 | 0 | 87-100 % | 3.0e-08 | 0 | 1 | 0 |
| density | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| density | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| density | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| combinatorial | normal | cgal_epeck | 9 | 27 | 6 | 0 | 9 | 10 | 0 | 2 | 24-63 % | 2.7e-15 | – | – | 0 |
| combinatorial | normal | manifold | 9 | 27 | 0 | 0 | 18 | 6 | 0 | 3 | 48-81 % | 9.7e-02 | – | – | 0 |
| combinatorial | normal | ours | 9 | 27 | 0 | 0 | 27 | 0 | 0 | 0 | 88-100 % | 1.2e-08 | 0 | 0 | 0 |
| combinatorial | high-valence-hub | cgal_epeck | 6 | 18 | 0 | 0 | 0 | 12 | 0 | 6 | 0-18 % | 4.9e-13 | – | – | 0 |
| combinatorial | high-valence-hub | manifold | 6 | 18 | 0 | 0 | 15 | 3 | 0 | 0 | 61-94 % | 5.8e-13 | – | – | 0 |
| combinatorial | high-valence-hub | ours | 6 | 18 | 0 | 0 | 17 | 1 | 0 | 0 | 74-99 % | 6.5e-10 | 0 | 1 | 0 |
| combinatorial | large-planar-patch | cgal_epeck | 15 | 45 | 18 | 0 | 13 | 14 | 0 | 0 | 31-66 % | 1.0e-13 | – | – | 0 |
| combinatorial | large-planar-patch | manifold | 15 | 45 | 18 | 0 | 24 | 0 | 0 | 3 | 72-96 % | 1.0e+00 | – | – | 0 |
| combinatorial | large-planar-patch | ours | 15 | 45 | 0 | 0 | 35 | 0 | 0 | 10 | 64-87 % | 3.0e-08 | 0 | 0 | 0 |
| combinatorial | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| combinatorial | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| combinatorial | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| rounding | well-shaped | cgal_epeck | 22 | 66 | 24 | 0 | 18 | 18 | 0 | 6 | 29-58 % | 3.3e-13 | – | – | 0 |
| rounding | well-shaped | manifold | 22 | 66 | 18 | 0 | 35 | 7 | 0 | 6 | 59-83 % | 1.0e+00 | – | – | 0 |
| rounding | well-shaped | ours | 22 | 66 | 0 | 0 | 56 | 0 | 0 | 10 | 74-92 % | 1.2e-08 | 0 | 0 | 0 |
| rounding | sliver-rich | cgal_epeck | 2 | 6 | 0 | 0 | 0 | 4 | 0 | 2 | 0-39 % | 4.9e-13 | – | – | 0 |
| rounding | sliver-rich | manifold | 2 | 6 | 0 | 0 | 4 | 2 | 0 | 0 | 30-90 % | 5.8e-13 | – | – | 0 |
| rounding | sliver-rich | ours | 2 | 6 | 0 | 0 | 5 | 1 | 0 | 0 | 44-97 % | 6.5e-10 | 0 | 1 | 0 |
| rounding | micro-cluster-prone | cgal_epeck | 6 | 18 | 0 | 0 | 4 | 14 | 0 | 0 | 9-45 % | 1.0e-13 | – | – | 0 |
| rounding | micro-cluster-prone | manifold | 6 | 18 | 0 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 1.9e-13 | – | – | 0 |
| rounding | micro-cluster-prone | ours | 6 | 18 | 0 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 3.0e-08 | 0 | 0 | 0 |
| rounding | unknown | cgal_epeck | 7 | 7 | 0 | 0 | 4 | 0 | 0 | 3 | 25-84 % | 0.0e+00 | – | – | 0 |
| rounding | unknown | manifold | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | – | – | 0 |
| rounding | unknown | ours | 7 | 7 | 0 | 0 | 7 | 0 | 0 | 0 | 65-100 % | 0.0e+00 | 0 | 0 | 0 |
| coordinates | far-from-origin | cgal_epeck | 5 | 15 | 0 | 0 | 13 | 2 | 0 | 0 | 62-96 % | 6.2e-15 | – | – | 0 |
| coordinates | far-from-origin | manifold | 5 | 15 | 0 | 0 | 10 | 2 | 0 | 3 | 42-85 % | 1.0e+00 | – | – | 0 |
| coordinates | far-from-origin | ours | 5 | 15 | 0 | 0 | 15 | 0 | 0 | 0 | 80-100 % | 1.2e-08 | 0 | 0 | 0 |
| coordinates | scale-mismatch | cgal_epeck | 3 | 9 | 0 | 0 | 5 | 4 | 0 | 0 | 27-81 % | 7.2e-16 | – | – | 0 |
| coordinates | scale-mismatch | manifold | 3 | 9 | 0 | 0 | 5 | 4 | 0 | 0 | 27-81 % | 1.1e-14 | – | – | 0 |
| coordinates | scale-mismatch | ours | 3 | 9 | 0 | 0 | 9 | 0 | 0 | 0 | 70-100 % | 1.2e-08 | 0 | 0 | 0 |
| coordinates | unknown | cgal_epeck | 29 | 73 | 24 | 0 | 8 | 30 | 0 | 11 | 9-29 % | 4.9e-13 | – | – | 0 |
| coordinates | unknown | manifold | 29 | 73 | 18 | 0 | 49 | 3 | 0 | 3 | 78-95 % | 9.7e-02 | – | – | 0 |
| coordinates | unknown | ours | 29 | 73 | 0 | 0 | 62 | 1 | 0 | 10 | 75-91 % | 3.0e-08 | 0 | 1 | 0 |
| operation | binary | cgal_epeck | 30 | 90 | 24 | 0 | 22 | 36 | 0 | 8 | 23-45 % | 4.9e-13 | – | – | 0 |
| operation | binary | manifold | 30 | 90 | 18 | 0 | 57 | 9 | 0 | 6 | 68-87 % | 1.0e+00 | – | – | 0 |
| operation | binary | ours | 30 | 90 | 0 | 0 | 79 | 1 | 0 | 10 | 79-93 % | 3.0e-08 | 0 | 1 | 0 |
| operation | short-chain | cgal_epeck | 1 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 21-100 % | 0.0e+00 | – | – | 0 |
| operation | short-chain | manifold | 1 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 21-100 % | 0.0e+00 | – | – | 0 |
| operation | short-chain | ours | 1 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 21-100 % | 0.0e+00 | 0 | 0 | 0 |
| operation | deep-chain | cgal_epeck | 2 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 34-100 % | 0.0e+00 | – | – | 0 |
| operation | deep-chain | manifold | 2 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 34-100 % | 0.0e+00 | – | – | 0 |
| operation | deep-chain | ours | 2 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 34-100 % | 0.0e+00 | 0 | 0 | 0 |
| operation | n-ary | cgal_epeck | 4 | 4 | 0 | 0 | 1 | 0 | 0 | 3 | 5-70 % | 0.0e+00 | – | – | 0 |
| operation | n-ary | manifold | 4 | 4 | 0 | 0 | 4 | 0 | 0 | 0 | 51-100 % | 0.0e+00 | – | – | 0 |
| operation | n-ary | ours | 4 | 4 | 0 | 0 | 4 | 0 | 0 | 0 | 51-100 % | 0.0e+00 | 0 | 0 | 0 |

### Timing on the shared subset

Per stratum: operations that all of cgal_epeck, manifold, ours solved (clean or degenerate-only). Ratios are per operation, method over ours. PAR-2 over the whole stratum (an operation not solved counts 2 x 300 s).

| axis | stratum | method | shared / operations | median ms | p90 ms | max ms | > 5 s | > 20 s | shifted geomean ms | ratio median | ratio geomean | ratio p90 | PAR-2 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 25 / 54 | 4 | 41 | 41 | 0 | 0 | 6 | 0.09 | 0.01 | 0.18 | 288.9 |
| scale | small | manifold | 25 / 54 | 2 | 16 | 23 | 0 | 0 | 3 | 0.05 | 0.05 | 0.12 | 266.7 |
| scale | small | ours | 25 / 54 | 48 | 128 | 234 | 0 | 0 | 50 | 1.00 | 1.00 | 1.00 | 111.2 |
| scale | asymmetric | cgal_epeck | 30 / 36 | 4 | 1462 | 1495 | 0 | 0 | 26 | 0.02 | 0.00 | 0.23 | 100.2 |
| scale | asymmetric | manifold | 30 / 36 | 2 | 3628 | 3975 | 0 | 0 | 31 | 0.06 | 0.08 | 0.33 | 0.7 |
| scale | asymmetric | ours | 30 / 36 | 41 | 11278 | 17569 | 3 | 0 | 139 | 1.00 | 1.00 | 1.00 | 1.7 |
| scale | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| scale | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| scale | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| validity | clean-manifold | cgal_epeck | 55 / 66 | 4 | 299 | 1495 | 0 | 0 | 15 | 0.06 | 0.00 | 0.22 | 72.8 |
| validity | clean-manifold | manifold | 55 / 66 | 2 | 314 | 3975 | 0 | 0 | 14 | 0.06 | 0.06 | 0.23 | 27.7 |
| validity | clean-manifold | ours | 55 / 66 | 48 | 1369 | 17569 | 3 | 0 | 89 | 1.00 | 1.00 | 1.00 | 1.0 |
| validity | self-intersecting | cgal_epeck | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | self-intersecting | manifold | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 300.0 |
| validity | self-intersecting | ours | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| validity | open-far | cgal_epeck | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-far | manifold | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-far | ours | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 200.1 |
| validity | open-crossed | cgal_epeck | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-crossed | manifold | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-crossed | ours | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 466.7 |
| validity | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| validity | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| validity | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| contact | generic-transverse | cgal_epeck | 55 / 84 | 4 | 299 | 1495 | 0 | 0 | 15 | 0.06 | 0.00 | 0.22 | 185.8 |
| contact | generic-transverse | manifold | 55 / 84 | 2 | 314 | 3975 | 0 | 0 | 14 | 0.06 | 0.06 | 0.23 | 150.3 |
| contact | generic-transverse | ours | 55 / 84 | 48 | 1369 | 17569 | 3 | 0 | 89 | 1.00 | 1.00 | 1.00 | 72.2 |
| contact | exact-coplanar | cgal_epeck | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| contact | exact-coplanar | manifold | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 400.0 |
| contact | exact-coplanar | ours | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| contact | near-coincident | cgal_epeck | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| contact | near-coincident | manifold | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 200.0 |
| contact | near-coincident | ours | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| contact | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| contact | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| contact | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| density | moderate | cgal_epeck | 27 / 51 | 0 | 4 | 4 | 0 | 0 | 1 | 0.00 | 0.00 | 0.09 | 282.4 |
| density | moderate | manifold | 27 / 51 | 1 | 2 | 5 | 0 | 0 | 1 | 0.05 | 0.04 | 0.09 | 247.1 |
| density | moderate | ours | 27 / 51 | 22 | 83 | 96 | 0 | 0 | 28 | 1.00 | 1.00 | 1.00 | 117.7 |
| density | dense-local | cgal_epeck | 28 / 39 | 8 | 1462 | 1495 | 0 | 0 | 43 | 0.10 | 0.11 | 0.32 | 123.3 |
| density | dense-local | manifold | 28 / 39 | 9 | 3628 | 3975 | 0 | 0 | 42 | 0.10 | 0.10 | 0.33 | 46.8 |
| density | dense-local | ours | 28 / 39 | 158 | 11278 | 17569 | 3 | 0 | 235 | 1.00 | 1.00 | 1.00 | 1.6 |
| density | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| density | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| density | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| combinatorial | normal | cgal_epeck | 19 / 27 | 0 | 8 | 8 | 0 | 0 | 1 | 0.00 | 0.00 | 0.10 | 177.8 |
| combinatorial | normal | manifold | 19 / 27 | 1 | 3 | 3 | 0 | 0 | 1 | 0.05 | 0.05 | 0.08 | 66.7 |
| combinatorial | normal | ours | 19 / 27 | 22 | 77 | 79 | 0 | 0 | 25 | 1.00 | 1.00 | 1.00 | 0.0 |
| combinatorial | high-valence-hub | cgal_epeck | 12 / 18 | 298 | 1468 | 1495 | 0 | 0 | 281 | 0.22 | 0.22 | 0.52 | 200.4 |
| combinatorial | high-valence-hub | manifold | 12 / 18 | 308 | 3776 | 3975 | 0 | 0 | 302 | 0.22 | 0.22 | 0.44 | 1.4 |
| combinatorial | high-valence-hub | ours | 12 / 18 | 1350 | 11612 | 17569 | 3 | 0 | 1232 | 1.00 | 1.00 | 1.00 | 3.4 |
| combinatorial | large-planar-patch | cgal_epeck | 24 / 45 | 4 | 7 | 7 | 0 | 0 | 3 | 0.06 | 0.01 | 0.10 | 240.0 |
| combinatorial | large-planar-patch | manifold | 24 / 45 | 2 | 9 | 11 | 0 | 0 | 3 | 0.04 | 0.04 | 0.12 | 280.0 |
| combinatorial | large-planar-patch | ours | 24 / 45 | 47 | 174 | 416 | 0 | 0 | 53 | 1.00 | 1.00 | 1.00 | 133.4 |
| combinatorial | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| combinatorial | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| combinatorial | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| rounding | well-shaped | cgal_epeck | 33 / 66 | 1 | 295 | 351 | 0 | 0 | 10 | 0.07 | 0.00 | 0.22 | 272.7 |
| rounding | well-shaped | manifold | 33 / 66 | 2 | 249 | 316 | 0 | 0 | 9 | 0.08 | 0.08 | 0.19 | 218.2 |
| rounding | well-shaped | ours | 33 / 66 | 22 | 569 | 1631 | 0 | 0 | 54 | 1.00 | 1.00 | 1.00 | 91.1 |
| rounding | sliver-rich | cgal_epeck | 4 / 6 | 1465 | 1495 | 1495 | 0 | 0 | 1471 | 0.13 | 0.18 | 0.71 | 201.0 |
| rounding | sliver-rich | manifold | 4 / 6 | 3702 | 3975 | 3975 | 0 | 0 | 3693 | 0.32 | 0.45 | 1.66 | 4.0 |
| rounding | sliver-rich | ours | 4 / 6 | 11445 | 17569 | 17569 | 3 | 0 | 8299 | 1.00 | 1.00 | 1.00 | 9.0 |
| rounding | micro-cluster-prone | cgal_epeck | 18 / 18 | 4 | 7 | 7 | 0 | 0 | 4 | 0.05 | 0.00 | 0.10 | 0.0 |
| rounding | micro-cluster-prone | manifold | 18 / 18 | 1 | 9 | 11 | 0 | 0 | 3 | 0.02 | 0.03 | 0.09 | 0.0 |
| rounding | micro-cluster-prone | ours | 18 / 18 | 68 | 175 | 416 | 0 | 0 | 72 | 1.00 | 1.00 | 1.00 | 0.1 |
| rounding | unknown | cgal_epeck | 4 / 7 | 16 | 278 | 278 | 0 | 0 | 29 | 0.16 | 0.15 | 0.28 | 257.2 |
| rounding | unknown | manifold | 4 / 7 | 5 | 56 | 56 | 0 | 0 | 10 | 0.05 | 0.04 | 0.06 | 0.0 |
| rounding | unknown | ours | 4 / 7 | 94 | 982 | 982 | 0 | 0 | 140 | 1.00 | 1.00 | 1.00 | 0.4 |
| coordinates | far-from-origin | cgal_epeck | 12 / 15 | 0 | 2 | 2 | 0 | 0 | 1 | 0.03 | 0.00 | 0.10 | 0.0 |
| coordinates | far-from-origin | manifold | 12 / 15 | 2 | 2 | 2 | 0 | 0 | 2 | 0.09 | 0.08 | 0.12 | 120.0 |
| coordinates | far-from-origin | ours | 12 / 15 | 18 | 23 | 24 | 0 | 0 | 18 | 1.00 | 1.00 | 1.00 | 0.0 |
| coordinates | scale-mismatch | cgal_epeck | 9 / 9 | 0 | 1 | 1 | 0 | 0 | 0 | 0.00 | 0.00 | 0.05 | 0.0 |
| coordinates | scale-mismatch | manifold | 9 / 9 | 1 | 1 | 1 | 0 | 0 | 1 | 0.06 | 0.06 | 0.08 | 0.0 |
| coordinates | scale-mismatch | ours | 9 / 9 | 18 | 22 | 22 | 0 | 0 | 18 | 1.00 | 1.00 | 1.00 | 0.0 |
| coordinates | unknown | cgal_epeck | 38 / 73 | 7 | 1461 | 1495 | 0 | 0 | 32 | 0.09 | 0.02 | 0.28 | 287.8 |
| coordinates | unknown | manifold | 38 / 73 | 3 | 3417 | 3975 | 0 | 0 | 27 | 0.05 | 0.06 | 0.32 | 173.0 |
| coordinates | unknown | ours | 38 / 73 | 110 | 2057 | 17569 | 3 | 0 | 196 | 1.00 | 1.00 | 1.00 | 83.1 |
| operation | binary | cgal_epeck | 55 / 90 | 4 | 299 | 1495 | 0 | 0 | 15 | 0.06 | 0.00 | 0.22 | 213.4 |
| operation | binary | manifold | 55 / 90 | 2 | 314 | 3975 | 0 | 0 | 14 | 0.06 | 0.06 | 0.23 | 160.3 |
| operation | binary | ours | 55 / 90 | 48 | 1369 | 17569 | 3 | 0 | 89 | 1.00 | 1.00 | 1.00 | 67.4 |
| operation | short-chain | cgal_epeck | 1 / 1 | 3 | 3 | 3 | 0 | 0 | 3 | 0.07 | 0.07 | 0.07 | 0.0 |
| operation | short-chain | manifold | 1 / 1 | 1 | 1 | 1 | 0 | 0 | 1 | 0.02 | 0.02 | 0.02 | 0.0 |
| operation | short-chain | ours | 1 / 1 | 43 | 43 | 43 | 0 | 0 | 43 | 1.00 | 1.00 | 1.00 | 0.0 |
| operation | deep-chain | cgal_epeck | 2 / 2 | 152 | 278 | 278 | 0 | 0 | 90 | 0.24 | 0.23 | 0.28 | 0.2 |
| operation | deep-chain | manifold | 2 / 2 | 32 | 56 | 56 | 0 | 0 | 24 | 0.06 | 0.06 | 0.06 | 0.0 |
| operation | deep-chain | ours | 2 / 2 | 556 | 982 | 982 | 0 | 0 | 361 | 1.00 | 1.00 | 1.00 | 0.6 |
| operation | n-ary | cgal_epeck | 1 / 4 | 7 | 7 | 7 | 0 | 0 | 7 | 0.12 | 0.12 | 0.12 | 450.0 |
| operation | n-ary | manifold | 1 / 4 | 2 | 2 | 2 | 0 | 0 | 2 | 0.03 | 0.03 | 0.03 | 0.0 |
| operation | n-ary | ours | 1 / 4 | 59 | 59 | 59 | 0 | 0 | 59 | 1.00 | 1.00 | 1.00 | 0.5 |

<details><summary>2-way blind spots (364)</summary>

- scale=small x validity=multi-component
- scale=small x validity=non-manifold-degenerate
- scale=medium x validity=clean-manifold
- scale=medium x validity=multi-component
- scale=medium x validity=self-intersecting
- scale=medium x validity=open-far
- scale=medium x validity=open-crossed
- scale=medium x validity=non-manifold-degenerate
- scale=large x validity=clean-manifold
- scale=large x validity=multi-component
- scale=large x validity=self-intersecting
- scale=large x validity=open-far
- scale=large x validity=open-crossed
- scale=large x validity=non-manifold-degenerate
- scale=asymmetric x validity=multi-component
- scale=asymmetric x validity=self-intersecting
- scale=asymmetric x validity=open-far
- scale=asymmetric x validity=open-crossed
- scale=asymmetric x validity=non-manifold-degenerate
- scale=small x contact=exact-touch-pinch
- scale=small x contact=disjoint-contained
- scale=medium x contact=generic-transverse
- scale=medium x contact=exact-coplanar
- scale=medium x contact=exact-touch-pinch
- scale=medium x contact=near-coincident
- scale=medium x contact=disjoint-contained
- scale=large x contact=generic-transverse
- scale=large x contact=exact-coplanar
- scale=large x contact=exact-touch-pinch
- scale=large x contact=near-coincident
- scale=large x contact=disjoint-contained
- scale=asymmetric x contact=exact-coplanar
- scale=asymmetric x contact=exact-touch-pinch
- scale=asymmetric x contact=near-coincident
- scale=asymmetric x contact=disjoint-contained
- scale=small x density=sparse
- scale=small x density=face-amplified
- scale=medium x density=sparse
- scale=medium x density=moderate
- scale=medium x density=dense-local
- scale=medium x density=face-amplified
- scale=large x density=sparse
- scale=large x density=moderate
- scale=large x density=dense-local
- scale=large x density=face-amplified
- scale=asymmetric x density=sparse
- scale=asymmetric x density=face-amplified
- scale=medium x combinatorial=normal
- scale=medium x combinatorial=high-valence-hub
- scale=medium x combinatorial=large-planar-patch
- scale=large x combinatorial=normal
- scale=large x combinatorial=high-valence-hub
- scale=large x combinatorial=large-planar-patch
- scale=small x rounding=sliver-rich
- scale=medium x rounding=well-shaped
- scale=medium x rounding=sliver-rich
- scale=medium x rounding=micro-cluster-prone
- scale=large x rounding=well-shaped
- scale=large x rounding=sliver-rich
- scale=large x rounding=micro-cluster-prone
- scale=small x coordinates=unit-origin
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
- scale=asymmetric x coordinates=full-mantissa
- scale=small x operation=short-chain
- scale=small x operation=deep-chain
- scale=small x operation=n-ary
- scale=medium x operation=binary
- scale=medium x operation=short-chain
- scale=medium x operation=deep-chain
- scale=medium x operation=n-ary
- scale=large x operation=binary
- scale=large x operation=short-chain
- scale=large x operation=deep-chain
- scale=large x operation=n-ary
- scale=asymmetric x operation=short-chain
- scale=asymmetric x operation=deep-chain
- scale=asymmetric x operation=n-ary
- validity=clean-manifold x contact=exact-coplanar
- validity=clean-manifold x contact=exact-touch-pinch
- validity=clean-manifold x contact=near-coincident
- validity=clean-manifold x contact=disjoint-contained
- validity=multi-component x contact=generic-transverse
- validity=multi-component x contact=exact-coplanar
- validity=multi-component x contact=exact-touch-pinch
- validity=multi-component x contact=near-coincident
- validity=multi-component x contact=disjoint-contained
- validity=self-intersecting x contact=generic-transverse
- validity=self-intersecting x contact=exact-touch-pinch
- validity=self-intersecting x contact=disjoint-contained
- validity=open-far x contact=exact-coplanar
- validity=open-far x contact=exact-touch-pinch
- validity=open-far x contact=near-coincident
- validity=open-far x contact=disjoint-contained
- validity=open-crossed x contact=exact-coplanar
- validity=open-crossed x contact=exact-touch-pinch
- validity=open-crossed x contact=near-coincident
- validity=open-crossed x contact=disjoint-contained
- validity=non-manifold-degenerate x contact=generic-transverse
- validity=non-manifold-degenerate x contact=exact-coplanar
- validity=non-manifold-degenerate x contact=exact-touch-pinch
- validity=non-manifold-degenerate x contact=near-coincident
- validity=non-manifold-degenerate x contact=disjoint-contained
- validity=clean-manifold x density=sparse
- validity=clean-manifold x density=face-amplified
- validity=multi-component x density=sparse
- validity=multi-component x density=moderate
- validity=multi-component x density=dense-local
- validity=multi-component x density=face-amplified
- validity=self-intersecting x density=sparse
- validity=self-intersecting x density=dense-local
- validity=self-intersecting x density=face-amplified
- validity=open-far x density=sparse
- validity=open-far x density=dense-local
- validity=open-far x density=face-amplified
- validity=open-crossed x density=sparse
- validity=open-crossed x density=dense-local
- validity=open-crossed x density=face-amplified
- validity=non-manifold-degenerate x density=sparse
- validity=non-manifold-degenerate x density=moderate
- validity=non-manifold-degenerate x density=dense-local
- validity=non-manifold-degenerate x density=face-amplified
- validity=multi-component x combinatorial=normal
- validity=multi-component x combinatorial=high-valence-hub
- validity=multi-component x combinatorial=large-planar-patch
- validity=self-intersecting x combinatorial=high-valence-hub
- validity=self-intersecting x combinatorial=large-planar-patch
- validity=open-far x combinatorial=normal
- validity=open-far x combinatorial=high-valence-hub
- validity=open-crossed x combinatorial=normal
- validity=open-crossed x combinatorial=high-valence-hub
- validity=non-manifold-degenerate x combinatorial=normal
- validity=non-manifold-degenerate x combinatorial=high-valence-hub
- validity=non-manifold-degenerate x combinatorial=large-planar-patch
- validity=multi-component x rounding=well-shaped
- validity=multi-component x rounding=sliver-rich
- validity=multi-component x rounding=micro-cluster-prone
- validity=self-intersecting x rounding=sliver-rich
- validity=self-intersecting x rounding=micro-cluster-prone
- validity=open-far x rounding=sliver-rich
- validity=open-far x rounding=micro-cluster-prone
- validity=open-crossed x rounding=sliver-rich
- validity=open-crossed x rounding=micro-cluster-prone
- validity=non-manifold-degenerate x rounding=well-shaped
- validity=non-manifold-degenerate x rounding=sliver-rich
- validity=non-manifold-degenerate x rounding=micro-cluster-prone
- validity=clean-manifold x coordinates=unit-origin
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
- validity=multi-component x operation=binary
- validity=multi-component x operation=short-chain
- validity=multi-component x operation=deep-chain
- validity=multi-component x operation=n-ary
- validity=self-intersecting x operation=short-chain
- validity=self-intersecting x operation=deep-chain
- validity=self-intersecting x operation=n-ary
- validity=open-far x operation=short-chain
- validity=open-far x operation=deep-chain
- validity=open-far x operation=n-ary
- validity=open-crossed x operation=short-chain
- validity=open-crossed x operation=deep-chain
- validity=open-crossed x operation=n-ary
- validity=non-manifold-degenerate x operation=binary
- validity=non-manifold-degenerate x operation=short-chain
- validity=non-manifold-degenerate x operation=deep-chain
- validity=non-manifold-degenerate x operation=n-ary
- contact=generic-transverse x density=sparse
- contact=generic-transverse x density=face-amplified
- contact=exact-coplanar x density=sparse
- contact=exact-coplanar x density=dense-local
- contact=exact-coplanar x density=face-amplified
- contact=exact-touch-pinch x density=sparse
- contact=exact-touch-pinch x density=moderate
- contact=exact-touch-pinch x density=dense-local
- contact=exact-touch-pinch x density=face-amplified
- contact=near-coincident x density=sparse
- contact=near-coincident x density=dense-local
- contact=near-coincident x density=face-amplified
- contact=disjoint-contained x density=sparse
- contact=disjoint-contained x density=moderate
- contact=disjoint-contained x density=dense-local
- contact=disjoint-contained x density=face-amplified
- contact=exact-coplanar x combinatorial=high-valence-hub
- contact=exact-coplanar x combinatorial=large-planar-patch
- contact=exact-touch-pinch x combinatorial=normal
- contact=exact-touch-pinch x combinatorial=high-valence-hub
- contact=exact-touch-pinch x combinatorial=large-planar-patch
- contact=near-coincident x combinatorial=high-valence-hub
- contact=near-coincident x combinatorial=large-planar-patch
- contact=disjoint-contained x combinatorial=normal
- contact=disjoint-contained x combinatorial=high-valence-hub
- contact=disjoint-contained x combinatorial=large-planar-patch
- contact=exact-coplanar x rounding=sliver-rich
- contact=exact-coplanar x rounding=micro-cluster-prone
- contact=exact-touch-pinch x rounding=well-shaped
- contact=exact-touch-pinch x rounding=sliver-rich
- contact=exact-touch-pinch x rounding=micro-cluster-prone
- contact=near-coincident x rounding=sliver-rich
- contact=near-coincident x rounding=micro-cluster-prone
- contact=disjoint-contained x rounding=well-shaped
- contact=disjoint-contained x rounding=sliver-rich
- contact=disjoint-contained x rounding=micro-cluster-prone
- contact=generic-transverse x coordinates=unit-origin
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
- contact=disjoint-contained x operation=binary
- contact=disjoint-contained x operation=short-chain
- contact=disjoint-contained x operation=deep-chain
- contact=disjoint-contained x operation=n-ary
- density=sparse x combinatorial=normal
- density=sparse x combinatorial=high-valence-hub
- density=sparse x combinatorial=large-planar-patch
- density=moderate x combinatorial=high-valence-hub
- density=face-amplified x combinatorial=normal
- density=face-amplified x combinatorial=high-valence-hub
- density=face-amplified x combinatorial=large-planar-patch
- density=sparse x rounding=well-shaped
- density=sparse x rounding=sliver-rich
- density=sparse x rounding=micro-cluster-prone
- density=moderate x rounding=sliver-rich
- density=face-amplified x rounding=well-shaped
- density=face-amplified x rounding=sliver-rich
- density=face-amplified x rounding=micro-cluster-prone
- density=sparse x coordinates=unit-origin
- density=sparse x coordinates=far-from-origin
- density=sparse x coordinates=scale-mismatch
- density=sparse x coordinates=full-mantissa
- density=moderate x coordinates=unit-origin
- density=moderate x coordinates=full-mantissa
- density=dense-local x coordinates=unit-origin
- density=dense-local x coordinates=scale-mismatch
- density=dense-local x coordinates=full-mantissa
- density=face-amplified x coordinates=unit-origin
- density=face-amplified x coordinates=far-from-origin
- density=face-amplified x coordinates=scale-mismatch
- density=face-amplified x coordinates=full-mantissa
- density=sparse x operation=binary
- density=sparse x operation=short-chain
- density=sparse x operation=deep-chain
- density=sparse x operation=n-ary
- density=moderate x operation=short-chain
- density=moderate x operation=deep-chain
- density=moderate x operation=n-ary
- density=dense-local x operation=short-chain
- density=dense-local x operation=deep-chain
- density=dense-local x operation=n-ary
- density=face-amplified x operation=binary
- density=face-amplified x operation=short-chain
- density=face-amplified x operation=deep-chain
- density=face-amplified x operation=n-ary
- combinatorial=normal x rounding=sliver-rich
- combinatorial=normal x rounding=micro-cluster-prone
- combinatorial=high-valence-hub x rounding=micro-cluster-prone
- combinatorial=large-planar-patch x rounding=sliver-rich
- combinatorial=normal x coordinates=unit-origin
- combinatorial=normal x coordinates=full-mantissa
- combinatorial=high-valence-hub x coordinates=unit-origin
- combinatorial=high-valence-hub x coordinates=far-from-origin
- combinatorial=high-valence-hub x coordinates=scale-mismatch
- combinatorial=high-valence-hub x coordinates=full-mantissa
- combinatorial=large-planar-patch x coordinates=unit-origin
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
- rounding=micro-cluster-prone x operation=short-chain
- rounding=micro-cluster-prone x operation=deep-chain
- rounding=micro-cluster-prone x operation=n-ary
- coordinates=unit-origin x operation=binary
- coordinates=unit-origin x operation=short-chain
- coordinates=unit-origin x operation=deep-chain
- coordinates=unit-origin x operation=n-ary
- coordinates=far-from-origin x operation=short-chain
- coordinates=far-from-origin x operation=deep-chain
- coordinates=far-from-origin x operation=n-ary
- coordinates=scale-mismatch x operation=short-chain
- coordinates=scale-mismatch x operation=deep-chain
- coordinates=scale-mismatch x operation=n-ary
- coordinates=full-mantissa x operation=binary
- coordinates=full-mantissa x operation=short-chain
- coordinates=full-mantissa x operation=deep-chain
- coordinates=full-mantissa x operation=n-ary

</details>
