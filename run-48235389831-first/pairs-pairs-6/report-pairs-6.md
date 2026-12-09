| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 3.04e-14 | 76 | 548 | 549 | – |
| abc-pairs-contact face-contact | manifold | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 1.83e-14 | 34 | 44 | 58 | – |
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 1.43e-14 | 330 | 472 | 495 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 10 | 30 | 25 | 0 | 5 | 3 | 0 | 0 | degenerate triangles 21, pinches 1 | 1.95e-14 | 2835 | 11915 | 11970 | – |
| abc-pairs-contact mirror | manifold | 10 | 30 | 30 | 0 | 0 | 12 | 0 | 0 | degenerate triangles 16, pinches 2 | 8.50e-15 | 41 | 237 | 237 | – |
| abc-pairs-contact mirror | ours | 10 | 30 | 30 | 0 | 0 | 23 | 0 | 0 | pinches 7 | 9.28e-08 | 914 | 3031 | 3337 | 320 |
| abc-pairs-contact partial-overlap | cgal_epeck | 13 | 39 | 39 | 0 | 0 | 35 | 1 | 0 | degenerate triangles 3 | 3.55e-14 | 35 | 77 | 80 | – |
| abc-pairs-contact partial-overlap | manifold | 13 | 39 | 39 | 0 | 0 | 30 | 1 | 0 | degenerate triangles 8 | 5.13e-14 | 42 | 60 | 60 | – |
| abc-pairs-contact partial-overlap | ours | 13 | 39 | 39 | 0 | 0 | 38 | 1 | 0 | – | 5.91e-14 | 298 | 534 | 559 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 7 | 21 | 18 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 5, not closed 13 | 1.34e-14 | 6450 | 30346 | 30346 | – |
| abc-pairs-contact ulp-shift | manifold | 7 | 21 | 21 | 0 | 0 | 14 | 1 | 0 | not closed 2, pinches 3, self-intersections 1 | 9.81e-15 | 69 | 166 | 172 | – |
| abc-pairs-contact ulp-shift | ours | 7 | 21 | 21 | 0 | 0 | 14 | 0 | 7 | – | 1.15e-08 | 1661 | 7703 | 11435 | 747 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 31 | 0 | 5 | 0 | 0 | 0 | degenerate triangles 8, not closed 23 | 2.40e-14 | 6583 | 26968 | 27090 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 25 | 1 | 0 | inside-out components 1, not closed 1, pinches 5, self-intersections 3 | 1.39e-14 | 72 | 271 | 272 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 1.09e-08 | 1894 | 13499 | 26110 | 905 |
