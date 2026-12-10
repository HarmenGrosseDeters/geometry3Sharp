| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 14 | 42 | 42 | 0 | 0 | 23 | 14 | 0 | degenerate triangles 4, pinches 1 | 1.39e-14 | 48 | 352 | 378 | – |
| abc-pairs-contact face-contact | manifold | 14 | 42 | 42 | 0 | 0 | 24 | 13 | 0 | degenerate triangles 3, empty (inconsistent) 1, self-intersections 1 | 5.66e-14 | 29 | 44 | 51 | – |
| abc-pairs-contact face-contact | ours | 14 | 42 | 42 | 0 | 0 | 27 | 14 | 0 | pinches 1 | 7.04e-14 | 223 | 380 | 440 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 15 | 45 | 38 | 0 | 7 | 5 | 0 | 0 | degenerate triangles 32, pinches 1 | 4.13e-14 | 1028 | 9692 | 9711 | – |
| abc-pairs-contact mirror | manifold | 15 | 45 | 45 | 0 | 0 | 15 | 0 | 0 | degenerate triangles 24, not closed 4, pinches 2 | 2.62e-14 | 48 | 356 | 364 | – |
| abc-pairs-contact mirror | ours | 15 | 45 | 45 | 0 | 0 | 33 | 0 | 0 | pinches 12 | 2.42e-05 | 912 | 2394 | 2779 | 51 |
| abc-pairs-contact partial-overlap | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.03e-14 | 29 | 119 | 133 | – |
| abc-pairs-contact partial-overlap | manifold | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.55e-14 | 30 | 38 | 38 | – |
| abc-pairs-contact partial-overlap | ours | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.09e-14 | 251 | 353 | 399 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 8 | 24 | 21 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 3, not closed 18 | 1.99e-14 | 2588 | 14673 | 14789 | – |
| abc-pairs-contact ulp-shift | manifold | 8 | 24 | 24 | 0 | 0 | 16 | 1 | 0 | inside-out components 1, not closed 5, self-intersections 1 | 2.98e-14 | 83 | 151 | 159 | – |
| abc-pairs-contact ulp-shift | ours | 8 | 24 | 24 | 0 | 0 | 16 | 0 | 8 | – | 3.62e-11 | 1278 | 3028 | 3142 | 884 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 5 | 15 | 13 | 0 | 2 | 0 | 0 | 0 | degenerate triangles 6, not closed 7 | 1.41e-14 | 2465 | 8215 | 8215 | – |
| abc-pairs-contact ulp-shift-few | manifold | 5 | 15 | 15 | 0 | 0 | 10 | 1 | 0 | degenerate triangles 2, self-intersections 2 | 6.05e-15 | 105 | 129 | 129 | – |
| abc-pairs-contact ulp-shift-few | ours | 5 | 15 | 15 | 0 | 0 | 10 | 0 | 5 | – | 7.20e-12 | 980 | 1677 | 1677 | 140 |
