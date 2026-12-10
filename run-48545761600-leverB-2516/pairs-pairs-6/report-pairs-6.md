| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 3.04e-14 | 84 | 522 | 523 | – |
| abc-pairs-contact face-contact | manifold | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 1.85e-14 | 28 | 35 | 44 | – |
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 1.43e-14 | 289 | 400 | 405 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 10 | 30 | 25 | 0 | 5 | 3 | 0 | 0 | degenerate triangles 21, pinches 1 | 1.95e-14 | 2838 | 11553 | 11650 | – |
| abc-pairs-contact mirror | manifold | 10 | 30 | 30 | 0 | 0 | 12 | 0 | 0 | degenerate triangles 16, pinches 2 | 9.78e-15 | 37 | 180 | 183 | – |
| abc-pairs-contact mirror | ours | 10 | 30 | 30 | 0 | 0 | 23 | 0 | 0 | pinches 7 | 9.28e-08 | 747 | 2109 | 2700 | 320 |
| abc-pairs-contact partial-overlap | cgal_epeck | 13 | 39 | 39 | 0 | 0 | 35 | 1 | 0 | degenerate triangles 3 | 3.55e-14 | 32 | 77 | 89 | – |
| abc-pairs-contact partial-overlap | manifold | 13 | 39 | 39 | 0 | 0 | 30 | 1 | 0 | degenerate triangles 8 | 5.13e-14 | 33 | 46 | 46 | – |
| abc-pairs-contact partial-overlap | ours | 13 | 39 | 39 | 0 | 0 | 38 | 1 | 0 | – | 5.91e-14 | 254 | 393 | 417 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 7 | 21 | 18 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 5, not closed 13 | 1.34e-14 | 5141 | 25928 | 25928 | – |
| abc-pairs-contact ulp-shift | manifold | 7 | 21 | 21 | 0 | 0 | 14 | 1 | 0 | not closed 2, pinches 3, self-intersections 1 | 9.32e-15 | 59 | 125 | 133 | – |
| abc-pairs-contact ulp-shift | ours | 7 | 21 | 21 | 0 | 0 | 14 | 0 | 7 | – | 1.15e-08 | 1249 | 4819 | 9588 | 747 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 31 | 0 | 5 | 0 | 0 | 0 | degenerate triangles 8, not closed 23 | 2.40e-14 | 5448 | 21539 | 21771 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 25 | 1 | 0 | inside-out components 1, not closed 1, pinches 5, self-intersections 3 | 1.02e-14 | 60 | 216 | 223 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 1.09e-08 | 1412 | 10645 | 11008 | 905 |
