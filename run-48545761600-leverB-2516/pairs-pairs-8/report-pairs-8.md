| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 13 | 8 | 0 | degenerate triangles 3 | 1.01e-14 | 204 | 2401 | 2441 | – |
| abc-pairs-contact face-contact | manifold | 8 | 24 | 24 | 0 | 0 | 14 | 8 | 0 | degenerate triangles 2 | 2.90e-14 | 32 | 41 | 49 | – |
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 3.24e-14 | 394 | 847 | 896 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 11 | 33 | 30 | 0 | 3 | 9 | 1 | 0 | degenerate triangles 20 | 1.96e-13 | 1082 | 12907 | 12910 | – |
| abc-pairs-contact mirror | manifold | 11 | 33 | 33 | 0 | 0 | 12 | 1 | 0 | degenerate triangles 19, self-intersections 1 | 1.56e-14 | 66 | 397 | 406 | – |
| abc-pairs-contact mirror | ours | 11 | 33 | 33 | 0 | 0 | 25 | 1 | 0 | pinches 7 | 5.46e-09 | 1122 | 2353 | 2501 | 52 |
| abc-pairs-contact partial-overlap | cgal_epeck | 11 | 33 | 33 | 0 | 0 | 27 | 0 | 0 | degenerate triangles 6 | 3.62e-14 | 50 | 281 | 283 | – |
| abc-pairs-contact partial-overlap | manifold | 11 | 33 | 33 | 0 | 0 | 19 | 0 | 0 | degenerate triangles 14 | 2.04e-14 | 32 | 49 | 50 | – |
| abc-pairs-contact partial-overlap | ours | 11 | 33 | 33 | 0 | 0 | 33 | 0 | 0 | – | 1.95e-11 | 352 | 527 | 620 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 13 | 39 | 35 | 0 | 4 | 0 | 0 | 0 | degenerate triangles 5, not closed 30 | 6.05e-14 | 7690 | 31363 | 31554 | – |
| abc-pairs-contact ulp-shift | manifold | 13 | 39 | 39 | 0 | 0 | 31 | 4 | 0 | not closed 2, self-intersections 2 | 9.70e-14 | 48 | 202 | 215 | – |
| abc-pairs-contact ulp-shift | ours | 13 | 39 | 39 | 0 | 0 | 26 | 0 | 13 | – | 1.26e-08 | 1448 | 11630 | 12387 | 771 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 7 | 21 | 19 | 0 | 2 | 0 | 0 | 0 | degenerate triangles 8, not closed 11 | 1.87e-13 | 4561 | 18873 | 18873 | – |
| abc-pairs-contact ulp-shift-few | manifold | 7 | 21 | 21 | 0 | 0 | 14 | 1 | 0 | degenerate triangles 2, not closed 2, pinches 1, self-intersections 1 | 2.72e-13 | 73 | 307 | 311 | – |
| abc-pairs-contact ulp-shift-few | ours | 7 | 21 | 21 | 0 | 0 | 14 | 0 | 7 | – | 3.73e-09 | 1457 | 2389 | 2414 | 414 |
