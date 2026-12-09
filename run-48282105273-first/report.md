### Coverage

22 cases, methods cgal_epeck, manifold, ours, ours_closed; strata from the row's features, the feature table or the row itself ("unknown": none decides).

| axis | populated / strata | cases per stratum | under-sampled (< 30) | empty | unknown |
|---|---|---|---|---|---|
| scale | 2 / 4 | small 15, asymmetric 7 | small, asymmetric | medium, large | 0 |
| validity | 4 / 6 | clean-manifold 14, self-intersecting 2, open-far 3, open-crossed 3 | clean-manifold, self-intersecting, open-far, open-crossed | multi-component, non-manifold-degenerate | 0 |
| contact | 3 / 5 | generic-transverse 20, exact-coplanar 1, near-coincident 1 | generic-transverse, exact-coplanar, near-coincident | exact-touch-pinch, disjoint-contained | 0 |
| density | 2 / 4 | moderate 12, dense-local 10 | moderate, dense-local | sparse, face-amplified | 0 |
| combinatorial | 3 / 3 | normal 4, high-valence-hub 6, large-planar-patch 12 | normal, high-valence-hub, large-planar-patch | – | 0 |
| rounding | 3 / 3 | well-shaped 14, sliver-rich 2, micro-cluster-prone 6 | well-shaped, sliver-rich, micro-cluster-prone | – | 0 |
| coordinates | 0 / 4 | – | – | unit-origin, far-from-origin, scale-mismatch, full-mantissa | 22 |
| operation | 1 / 4 | binary 22 | binary | short-chain, deep-chain, n-ary | 0 |

2-way coverage: 90 of 473 cells have a case (19 %); 383 blind spots.

Worst stratum for ours: validity = open-crossed: clean 22.2 %, broken or failed 77.8 % of 9 operations.

### Outcomes per stratum

| axis | stratum | method | cases | operations | rejected | failed | clean | degenerate-only | emptied by rule | broken | clean (95 % Wilson, without the emptied) | max identity error | removed components | effort-limit hits | clean of which pinched |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 15 | 45 | 24 | 0 | 2 | 17 | 0 | 2 | 3-29 % | 7.2e-15 | – | – | 0 |
| scale | small | manifold | 15 | 45 | 18 | 0 | 24 | 0 | 0 | 3 | 72-96 % | 9.7e-02 | – | – | 0 |
| scale | small | ours | 15 | 45 | 0 | 0 | 35 | 0 | 0 | 10 | 64-87 % | 3.0e-08 | 0 | 0 | 0 |
| scale | small | ours_closed | 15 | 45 | 18 | 0 | 27 | 0 | 0 | 0 | 88-100 % | 3.0e-08 | – | – | 0 |
| scale | asymmetric | cgal_epeck | 7 | 21 | 0 | 0 | 2 | 13 | 0 | 6 | 3-29 % | 4.9e-13 | – | – | 0 |
| scale | asymmetric | manifold | 7 | 21 | 0 | 0 | 18 | 3 | 0 | 0 | 65-95 % | 5.8e-13 | – | – | 0 |
| scale | asymmetric | ours | 7 | 21 | 0 | 0 | 20 | 1 | 0 | 0 | 77-99 % | 3.0e-08 | 0 | 1 | 0 |
| scale | asymmetric | ours_closed | 7 | 21 | 0 | 0 | 20 | 1 | 0 | 0 | 77-99 % | 3.0e-08 | – | – | 0 |
| validity | clean-manifold | cgal_epeck | 14 | 42 | 0 | 0 | 4 | 30 | 0 | 8 | 4-22 % | 4.9e-13 | – | – | 0 |
| validity | clean-manifold | manifold | 14 | 42 | 0 | 0 | 39 | 3 | 0 | 0 | 81-98 % | 5.8e-13 | – | – | 0 |
| validity | clean-manifold | ours | 14 | 42 | 0 | 0 | 41 | 1 | 0 | 0 | 88-100 % | 3.0e-08 | 0 | 1 | 0 |
| validity | clean-manifold | ours_closed | 14 | 42 | 0 | 0 | 41 | 1 | 0 | 0 | 88-100 % | 3.0e-08 | – | – | 0 |
| validity | self-intersecting | cgal_epeck | 2 | 6 | 6 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | self-intersecting | manifold | 2 | 6 | 0 | 0 | 3 | 0 | 0 | 3 | 19-81 % | 9.7e-02 | – | – | 0 |
| validity | self-intersecting | ours | 2 | 6 | 0 | 0 | 6 | 0 | 0 | 0 | 61-100 % | 5.2e-16 | 0 | 0 | 0 |
| validity | self-intersecting | ours_closed | 2 | 6 | 0 | 0 | 6 | 0 | 0 | 0 | 61-100 % | 5.2e-16 | – | – | 0 |
| validity | open-far | cgal_epeck | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-far | manifold | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-far | ours | 3 | 9 | 0 | 0 | 6 | 0 | 0 | 3 | 35-88 % | 1.7e-14 | 0 | 0 | 0 |
| validity | open-far | ours_closed | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-crossed | cgal_epeck | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-crossed | manifold | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| validity | open-crossed | ours | 3 | 9 | 0 | 0 | 2 | 0 | 0 | 7 | 6-55 % | 1.8e-14 | 0 | 0 | 0 |
| validity | open-crossed | ours_closed | 3 | 9 | 9 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| contact | generic-transverse | cgal_epeck | 20 | 60 | 18 | 0 | 4 | 30 | 0 | 8 | 4-22 % | 4.9e-13 | – | – | 0 |
| contact | generic-transverse | manifold | 20 | 60 | 18 | 0 | 39 | 3 | 0 | 0 | 81-98 % | 5.8e-13 | – | – | 0 |
| contact | generic-transverse | ours | 20 | 60 | 0 | 0 | 49 | 1 | 0 | 10 | 70-89 % | 3.0e-08 | 0 | 1 | 0 |
| contact | generic-transverse | ours_closed | 20 | 60 | 18 | 0 | 41 | 1 | 0 | 0 | 88-100 % | 3.0e-08 | – | – | 0 |
| contact | exact-coplanar | cgal_epeck | 1 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| contact | exact-coplanar | manifold | 1 | 3 | 0 | 0 | 1 | 0 | 0 | 2 | 6-79 % | 9.7e-02 | – | – | 0 |
| contact | exact-coplanar | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 1.7e-16 | 0 | 0 | 0 |
| contact | exact-coplanar | ours_closed | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 1.7e-16 | – | – | 0 |
| contact | near-coincident | cgal_epeck | 1 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | nan-nan % | 0.0e+00 | – | – | 0 |
| contact | near-coincident | manifold | 1 | 3 | 0 | 0 | 2 | 0 | 0 | 1 | 21-94 % | 9.7e-02 | – | – | 0 |
| contact | near-coincident | ours | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 5.2e-16 | 0 | 0 | 0 |
| contact | near-coincident | ours_closed | 1 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 44-100 % | 5.2e-16 | – | – | 0 |
| density | moderate | cgal_epeck | 12 | 36 | 24 | 0 | 2 | 10 | 0 | 0 | 5-45 % | 6.6e-15 | – | – | 0 |
| density | moderate | manifold | 12 | 36 | 18 | 0 | 15 | 0 | 0 | 3 | 61-94 % | 9.7e-02 | – | – | 0 |
| density | moderate | ours | 12 | 36 | 0 | 0 | 26 | 0 | 0 | 10 | 56-84 % | 3.0e-08 | 0 | 0 | 0 |
| density | moderate | ours_closed | 12 | 36 | 18 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 3.0e-08 | – | – | 0 |
| density | dense-local | cgal_epeck | 10 | 30 | 0 | 0 | 2 | 20 | 0 | 8 | 2-21 % | 4.9e-13 | – | – | 0 |
| density | dense-local | manifold | 10 | 30 | 0 | 0 | 27 | 3 | 0 | 0 | 74-97 % | 5.8e-13 | – | – | 0 |
| density | dense-local | ours | 10 | 30 | 0 | 0 | 29 | 1 | 0 | 0 | 83-99 % | 3.0e-08 | 0 | 1 | 0 |
| density | dense-local | ours_closed | 10 | 30 | 0 | 0 | 29 | 1 | 0 | 0 | 83-99 % | 3.0e-08 | – | – | 0 |
| combinatorial | normal | cgal_epeck | 4 | 12 | 6 | 0 | 0 | 4 | 0 | 2 | 0-39 % | 2.7e-15 | – | – | 0 |
| combinatorial | normal | manifold | 4 | 12 | 0 | 0 | 9 | 0 | 0 | 3 | 47-91 % | 9.7e-02 | – | – | 0 |
| combinatorial | normal | ours | 4 | 12 | 0 | 0 | 12 | 0 | 0 | 0 | 76-100 % | 1.3e-15 | 0 | 0 | 0 |
| combinatorial | normal | ours_closed | 4 | 12 | 0 | 0 | 12 | 0 | 0 | 0 | 76-100 % | 1.3e-15 | – | – | 0 |
| combinatorial | high-valence-hub | cgal_epeck | 6 | 18 | 0 | 0 | 0 | 12 | 0 | 6 | 0-18 % | 4.9e-13 | – | – | 0 |
| combinatorial | high-valence-hub | manifold | 6 | 18 | 0 | 0 | 15 | 3 | 0 | 0 | 61-94 % | 5.8e-13 | – | – | 0 |
| combinatorial | high-valence-hub | ours | 6 | 18 | 0 | 0 | 17 | 1 | 0 | 0 | 74-99 % | 6.2e-10 | 0 | 1 | 0 |
| combinatorial | high-valence-hub | ours_closed | 6 | 18 | 0 | 0 | 17 | 1 | 0 | 0 | 74-99 % | 6.2e-10 | – | – | 0 |
| combinatorial | large-planar-patch | cgal_epeck | 12 | 36 | 18 | 0 | 4 | 14 | 0 | 0 | 9-45 % | 1.0e-13 | – | – | 0 |
| combinatorial | large-planar-patch | manifold | 12 | 36 | 18 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 1.9e-13 | – | – | 0 |
| combinatorial | large-planar-patch | ours | 12 | 36 | 0 | 0 | 26 | 0 | 0 | 10 | 56-84 % | 3.0e-08 | 0 | 0 | 0 |
| combinatorial | large-planar-patch | ours_closed | 12 | 36 | 18 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 3.0e-08 | – | – | 0 |
| rounding | well-shaped | cgal_epeck | 14 | 42 | 24 | 0 | 0 | 12 | 0 | 6 | 0-18 % | 3.3e-13 | – | – | 0 |
| rounding | well-shaped | manifold | 14 | 42 | 18 | 0 | 20 | 1 | 0 | 3 | 64-93 % | 9.7e-02 | – | – | 0 |
| rounding | well-shaped | ours | 14 | 42 | 0 | 0 | 32 | 0 | 0 | 10 | 61-87 % | 6.2e-10 | 0 | 0 | 0 |
| rounding | well-shaped | ours_closed | 14 | 42 | 18 | 0 | 24 | 0 | 0 | 0 | 86-100 % | 6.2e-10 | – | – | 0 |
| rounding | sliver-rich | cgal_epeck | 2 | 6 | 0 | 0 | 0 | 4 | 0 | 2 | 0-39 % | 4.9e-13 | – | – | 0 |
| rounding | sliver-rich | manifold | 2 | 6 | 0 | 0 | 4 | 2 | 0 | 0 | 30-90 % | 5.8e-13 | – | – | 0 |
| rounding | sliver-rich | ours | 2 | 6 | 0 | 0 | 5 | 1 | 0 | 0 | 44-97 % | 5.4e-10 | 0 | 1 | 0 |
| rounding | sliver-rich | ours_closed | 2 | 6 | 0 | 0 | 5 | 1 | 0 | 0 | 44-97 % | 5.4e-10 | – | – | 0 |
| rounding | micro-cluster-prone | cgal_epeck | 6 | 18 | 0 | 0 | 4 | 14 | 0 | 0 | 9-45 % | 1.0e-13 | – | – | 0 |
| rounding | micro-cluster-prone | manifold | 6 | 18 | 0 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 1.9e-13 | – | – | 0 |
| rounding | micro-cluster-prone | ours | 6 | 18 | 0 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 3.0e-08 | 0 | 0 | 0 |
| rounding | micro-cluster-prone | ours_closed | 6 | 18 | 0 | 0 | 18 | 0 | 0 | 0 | 82-100 % | 3.0e-08 | – | – | 0 |
| coordinates | unknown | cgal_epeck | 22 | 66 | 24 | 0 | 4 | 30 | 0 | 8 | 4-22 % | 4.9e-13 | – | – | 0 |
| coordinates | unknown | manifold | 22 | 66 | 18 | 0 | 42 | 3 | 0 | 3 | 75-94 % | 9.7e-02 | – | – | 0 |
| coordinates | unknown | ours | 22 | 66 | 0 | 0 | 55 | 1 | 0 | 10 | 73-90 % | 3.0e-08 | 0 | 1 | 0 |
| coordinates | unknown | ours_closed | 22 | 66 | 18 | 0 | 47 | 1 | 0 | 0 | 89-100 % | 3.0e-08 | – | – | 0 |
| operation | binary | cgal_epeck | 22 | 66 | 24 | 0 | 4 | 30 | 0 | 8 | 4-22 % | 4.9e-13 | – | – | 0 |
| operation | binary | manifold | 22 | 66 | 18 | 0 | 42 | 3 | 0 | 3 | 75-94 % | 9.7e-02 | – | – | 0 |
| operation | binary | ours | 22 | 66 | 0 | 0 | 55 | 1 | 0 | 10 | 73-90 % | 3.0e-08 | 0 | 1 | 0 |
| operation | binary | ours_closed | 22 | 66 | 18 | 0 | 47 | 1 | 0 | 0 | 89-100 % | 3.0e-08 | – | – | 0 |

### Timing on the shared subset

Per stratum: operations that all of cgal_epeck, manifold, ours, ours_closed solved (clean or degenerate-only). Ratios are per operation, method over ours. PAR-2 over the whole stratum (an operation not solved counts 2 x 300 s).

| axis | stratum | method | shared / operations | median ms | p90 ms | max ms | > 5 s | > 20 s | shifted geomean ms | ratio median | ratio geomean | ratio p90 | PAR-2 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale | small | cgal_epeck | 19 / 45 | 4 | 39 | 39 | 0 | 0 | 7 | 0.09 | 0.00 | 0.12 | 346.7 |
| scale | small | manifold | 19 / 45 | 1 | 19 | 19 | 0 | 0 | 3 | 0.03 | 0.03 | 0.15 | 280.0 |
| scale | small | ours | 19 / 45 | 70 | 315 | 316 | 0 | 0 | 67 | 1.00 | 1.00 | 1.00 | 133.4 |
| scale | small | ours_closed | 19 / 45 | 70 | 309 | 323 | 0 | 0 | 67 | 1.00 | 1.01 | 1.04 | 240.0 |
| scale | asymmetric | cgal_epeck | 15 / 21 | 286 | 1414 | 1596 | 0 | 0 | 121 | 0.05 | 0.06 | 0.37 | 171.8 |
| scale | asymmetric | manifold | 15 / 21 | 213 | 3090 | 3233 | 0 | 0 | 129 | 0.05 | 0.06 | 0.42 | 1.0 |
| scale | asymmetric | ours | 15 / 21 | 513 | 74245 | 75012 | 6 | 3 | 1556 | 1.00 | 1.00 | 1.00 | 15.2 |
| scale | asymmetric | ours_closed | 15 / 21 | 517 | 75304 | 76956 | 6 | 3 | 1551 | 1.00 | 1.00 | 1.03 | 15.4 |
| validity | clean-manifold | cgal_epeck | 34 / 42 | 7 | 1384 | 1596 | 0 | 0 | 32 | 0.06 | 0.01 | 0.17 | 114.5 |
| validity | clean-manifold | manifold | 34 / 42 | 3 | 2780 | 3233 | 0 | 0 | 28 | 0.04 | 0.04 | 0.15 | 0.5 |
| validity | clean-manifold | ours | 34 / 42 | 108 | 5569 | 75012 | 6 | 3 | 281 | 1.00 | 1.00 | 1.00 | 7.7 |
| validity | clean-manifold | ours_closed | 34 / 42 | 110 | 5409 | 76956 | 6 | 3 | 281 | 1.00 | 1.00 | 1.03 | 7.7 |
| validity | self-intersecting | cgal_epeck | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | self-intersecting | manifold | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 300.0 |
| validity | self-intersecting | ours | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| validity | self-intersecting | ours_closed | 0 / 6 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| validity | open-far | cgal_epeck | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-far | manifold | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-far | ours | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 200.1 |
| validity | open-far | ours_closed | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-crossed | cgal_epeck | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-crossed | manifold | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| validity | open-crossed | ours | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 466.7 |
| validity | open-crossed | ours_closed | 0 / 9 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| contact | generic-transverse | cgal_epeck | 34 / 60 | 7 | 1384 | 1596 | 0 | 0 | 32 | 0.06 | 0.01 | 0.17 | 260.1 |
| contact | generic-transverse | manifold | 34 / 60 | 3 | 2780 | 3233 | 0 | 0 | 28 | 0.04 | 0.04 | 0.15 | 180.4 |
| contact | generic-transverse | ours | 34 / 60 | 108 | 5569 | 75012 | 6 | 3 | 281 | 1.00 | 1.00 | 1.00 | 105.4 |
| contact | generic-transverse | ours_closed | 34 / 60 | 110 | 5409 | 76956 | 6 | 3 | 281 | 1.00 | 1.00 | 1.03 | 185.4 |
| contact | exact-coplanar | cgal_epeck | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| contact | exact-coplanar | manifold | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 400.0 |
| contact | exact-coplanar | ours | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| contact | exact-coplanar | ours_closed | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| contact | near-coincident | cgal_epeck | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 600.0 |
| contact | near-coincident | manifold | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 200.0 |
| contact | near-coincident | ours | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| contact | near-coincident | ours_closed | 0 / 3 | nan | nan | nan | 0 | 0 | nan | nan | nan | nan | 0.0 |
| density | moderate | cgal_epeck | 12 / 36 | 4 | 4 | 4 | 0 | 0 | 3 | 0.05 | 0.00 | 0.09 | 400.0 |
| density | moderate | manifold | 12 / 36 | 1 | 1 | 6 | 0 | 0 | 1 | 0.02 | 0.03 | 0.10 | 350.0 |
| density | moderate | ours | 12 / 36 | 46 | 90 | 94 | 0 | 0 | 46 | 1.00 | 1.00 | 1.00 | 166.7 |
| density | moderate | ours_closed | 12 / 36 | 46 | 89 | 94 | 0 | 0 | 46 | 1.00 | 1.00 | 1.02 | 300.0 |
| density | dense-local | cgal_epeck | 22 / 30 | 39 | 1395 | 1596 | 0 | 0 | 69 | 0.08 | 0.07 | 0.32 | 160.2 |
| density | dense-local | manifold | 22 / 30 | 15 | 2985 | 3233 | 0 | 0 | 63 | 0.05 | 0.05 | 0.15 | 0.7 |
| density | dense-local | ours | 22 / 30 | 292 | 70083 | 75012 | 6 | 3 | 704 | 1.00 | 1.00 | 1.00 | 10.7 |
| density | dense-local | ours_closed | 22 / 30 | 294 | 70312 | 76956 | 6 | 3 | 704 | 1.00 | 1.00 | 1.03 | 10.8 |
| combinatorial | normal | cgal_epeck | 4 / 12 | 7 | 7 | 7 | 0 | 0 | 7 | 0.09 | 0.09 | 0.09 | 400.0 |
| combinatorial | normal | manifold | 4 / 12 | 3 | 3 | 3 | 0 | 0 | 3 | 0.04 | 0.04 | 0.04 | 150.0 |
| combinatorial | normal | ours | 4 / 12 | 76 | 79 | 79 | 0 | 0 | 75 | 1.00 | 1.00 | 1.00 | 0.0 |
| combinatorial | normal | ours_closed | 4 / 12 | 76 | 79 | 79 | 0 | 0 | 75 | 1.00 | 1.00 | 1.01 | 0.0 |
| combinatorial | high-valence-hub | cgal_epeck | 12 / 18 | 292 | 1414 | 1596 | 0 | 0 | 277 | 0.10 | 0.09 | 0.37 | 200.4 |
| combinatorial | high-valence-hub | manifold | 12 / 18 | 261 | 3090 | 3233 | 0 | 0 | 266 | 0.05 | 0.08 | 0.42 | 1.2 |
| combinatorial | high-valence-hub | ours | 12 / 18 | 4452 | 74245 | 75012 | 6 | 3 | 2948 | 1.00 | 1.00 | 1.00 | 17.8 |
| combinatorial | high-valence-hub | ours_closed | 12 / 18 | 4456 | 75304 | 76956 | 6 | 3 | 2974 | 1.01 | 1.01 | 1.04 | 17.9 |
| combinatorial | large-planar-patch | cgal_epeck | 18 / 36 | 4 | 7 | 7 | 0 | 0 | 4 | 0.05 | 0.00 | 0.10 | 300.0 |
| combinatorial | large-planar-patch | manifold | 18 / 36 | 1 | 10 | 10 | 0 | 0 | 3 | 0.02 | 0.03 | 0.10 | 300.0 |
| combinatorial | large-planar-patch | ours | 18 / 36 | 66 | 178 | 414 | 0 | 0 | 71 | 1.00 | 1.00 | 1.00 | 166.7 |
| combinatorial | large-planar-patch | ours_closed | 18 / 36 | 64 | 175 | 409 | 0 | 0 | 71 | 1.00 | 1.00 | 1.02 | 300.0 |
| rounding | well-shaped | cgal_epeck | 12 / 42 | 39 | 296 | 374 | 0 | 0 | 55 | 0.09 | 0.12 | 0.32 | 428.6 |
| rounding | well-shaped | manifold | 12 / 42 | 18 | 264 | 267 | 0 | 0 | 35 | 0.05 | 0.06 | 0.15 | 300.0 |
| rounding | well-shaped | ours | 12 / 42 | 292 | 5191 | 5569 | 3 | 0 | 388 | 1.00 | 1.00 | 1.00 | 143.4 |
| rounding | well-shaped | ours_closed | 12 / 42 | 294 | 5224 | 5409 | 3 | 0 | 390 | 1.00 | 1.01 | 1.03 | 257.7 |
| rounding | sliver-rich | cgal_epeck | 4 / 6 | 1404 | 1596 | 1596 | 0 | 0 | 1445 | 0.02 | 0.04 | 0.37 | 201.0 |
| rounding | sliver-rich | manifold | 4 / 6 | 3038 | 3233 | 3233 | 0 | 0 | 3017 | 0.04 | 0.09 | 0.74 | 3.3 |
| rounding | sliver-rich | ours | 4 / 6 | 72164 | 75012 | 75012 | 3 | 3 | 34792 | 1.00 | 1.00 | 1.00 | 49.5 |
| rounding | sliver-rich | ours_closed | 4 / 6 | 72808 | 76956 | 76956 | 3 | 3 | 35229 | 1.01 | 1.01 | 1.04 | 49.9 |
| rounding | micro-cluster-prone | cgal_epeck | 18 / 18 | 4 | 7 | 7 | 0 | 0 | 4 | 0.05 | 0.00 | 0.10 | 0.0 |
| rounding | micro-cluster-prone | manifold | 18 / 18 | 1 | 10 | 10 | 0 | 0 | 3 | 0.02 | 0.03 | 0.10 | 0.0 |
| rounding | micro-cluster-prone | ours | 18 / 18 | 66 | 178 | 414 | 0 | 0 | 71 | 1.00 | 1.00 | 1.00 | 0.1 |
| rounding | micro-cluster-prone | ours_closed | 18 / 18 | 64 | 175 | 409 | 0 | 0 | 71 | 1.00 | 1.00 | 1.02 | 0.1 |
| coordinates | unknown | cgal_epeck | 34 / 66 | 7 | 1384 | 1596 | 0 | 0 | 32 | 0.06 | 0.01 | 0.17 | 291.0 |
| coordinates | unknown | manifold | 34 / 66 | 3 | 2780 | 3233 | 0 | 0 | 28 | 0.04 | 0.04 | 0.15 | 191.2 |
| coordinates | unknown | ours | 34 / 66 | 108 | 5569 | 75012 | 6 | 3 | 281 | 1.00 | 1.00 | 1.00 | 95.8 |
| coordinates | unknown | ours_closed | 34 / 66 | 110 | 5409 | 76956 | 6 | 3 | 281 | 1.00 | 1.00 | 1.03 | 168.6 |
| operation | binary | cgal_epeck | 34 / 66 | 7 | 1384 | 1596 | 0 | 0 | 32 | 0.06 | 0.01 | 0.17 | 291.0 |
| operation | binary | manifold | 34 / 66 | 3 | 2780 | 3233 | 0 | 0 | 28 | 0.04 | 0.04 | 0.15 | 191.2 |
| operation | binary | ours | 34 / 66 | 108 | 5569 | 75012 | 6 | 3 | 281 | 1.00 | 1.00 | 1.00 | 95.8 |
| operation | binary | ours_closed | 34 / 66 | 110 | 5409 | 76956 | 6 | 3 | 281 | 1.00 | 1.00 | 1.03 | 168.6 |

<details><summary>2-way blind spots (383)</summary>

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
- scale=asymmetric x density=moderate
- scale=asymmetric x density=face-amplified
- scale=medium x combinatorial=normal
- scale=medium x combinatorial=high-valence-hub
- scale=medium x combinatorial=large-planar-patch
- scale=large x combinatorial=normal
- scale=large x combinatorial=high-valence-hub
- scale=large x combinatorial=large-planar-patch
- scale=asymmetric x combinatorial=normal
- scale=small x rounding=sliver-rich
- scale=medium x rounding=well-shaped
- scale=medium x rounding=sliver-rich
- scale=medium x rounding=micro-cluster-prone
- scale=large x rounding=well-shaped
- scale=large x rounding=sliver-rich
- scale=large x rounding=micro-cluster-prone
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
