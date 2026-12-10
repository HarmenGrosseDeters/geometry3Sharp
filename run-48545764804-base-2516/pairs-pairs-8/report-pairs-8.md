| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 13 | 8 | 0 | degenerate triangles 3 | 1.01e-14 | 191 | 2332 | 2388 | – |
| abc-pairs-contact face-contact | manifold | 8 | 24 | 24 | 0 | 0 | 14 | 8 | 0 | degenerate triangles 2 | 2.90e-14 | 28 | 35 | 42 | – |
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 3.24e-14 | 296 | 667 | 705 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 11 | 33 | 30 | 0 | 3 | 9 | 1 | 0 | degenerate triangles 20 | 1.96e-13 | 1042 | 12345 | 12366 | – |
| abc-pairs-contact mirror | manifold | 11 | 33 | 33 | 0 | 0 | 12 | 1 | 0 | degenerate triangles 19, self-intersections 1 | 1.56e-14 | 56 | 347 | 351 | – |
| abc-pairs-contact mirror | ours | 11 | 33 | 33 | 0 | 0 | 25 | 1 | 0 | pinches 7 | 5.46e-09 | 931 | 1987 | 2044 | 52 |
| abc-pairs-contact partial-overlap | cgal_epeck | 11 | 33 | 33 | 0 | 0 | 27 | 0 | 0 | degenerate triangles 6 | 3.62e-14 | 48 | 260 | 277 | – |
| abc-pairs-contact partial-overlap | manifold | 11 | 33 | 33 | 0 | 0 | 19 | 0 | 0 | degenerate triangles 14 | 2.04e-14 | 29 | 42 | 42 | – |
| abc-pairs-contact partial-overlap | ours | 11 | 33 | 33 | 0 | 0 | 33 | 0 | 0 | – | 1.95e-11 | 283 | 372 | 406 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 13 | 39 | 35 | 0 | 4 | 0 | 0 | 0 | degenerate triangles 5, not closed 30 | 6.05e-14 | 6690 | 25591 | 25705 | – |
| abc-pairs-contact ulp-shift | manifold | 13 | 39 | 39 | 0 | 0 | 31 | 4 | 0 | not closed 2, self-intersections 2 | 9.70e-14 | 42 | 183 | 189 | – |
| abc-pairs-contact ulp-shift | ours | 13 | 39 | 39 | 0 | 0 | 26 | 0 | 13 | – | 1.26e-08 | 1065 | 10735 | 10826 | 771 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 7 | 21 | 19 | 0 | 2 | 0 | 0 | 0 | degenerate triangles 8, not closed 11 | 1.87e-13 | 3879 | 17396 | 17396 | – |
| abc-pairs-contact ulp-shift-few | manifold | 7 | 21 | 21 | 0 | 0 | 14 | 1 | 0 | degenerate triangles 2, not closed 2, pinches 1, self-intersections 1 | 2.72e-13 | 62 | 255 | 255 | – |
| abc-pairs-contact ulp-shift-few | ours | 7 | 21 | 21 | 0 | 0 | 14 | 0 | 7 | – | 3.73e-09 | 1066 | 1895 | 1906 | 414 |
