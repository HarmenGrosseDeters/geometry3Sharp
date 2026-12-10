| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 9 | 27 | 27 | 0 | 0 | 17 | 9 | 0 | degenerate triangles 1 | 1.66e-14 | 60 | 4605 | 4669 | – |
| abc-pairs-contact face-contact | manifold | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 6.40e-14 | 37 | 50 | 50 | – |
| abc-pairs-contact face-contact | ours | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 8.61e-14 | 310 | 1123 | 1150 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 12 | 36 | 34 | 0 | 2 | 11 | 0 | 0 | degenerate triangles 21, pinches 2 | 3.52e-14 | 1822 | 5674 | 5681 | – |
| abc-pairs-contact mirror | manifold | 12 | 36 | 36 | 0 | 0 | 14 | 0 | 0 | degenerate triangles 18, not closed 1, pinches 2, self-intersections 1 | 1.51e-14 | 52 | 195 | 205 | – |
| abc-pairs-contact mirror | ours | 12 | 36 | 36 | 0 | 0 | 29 | 0 | 0 | pinches 7 | 4.15e-09 | 1028 | 1524 | 1754 | 2 |
| abc-pairs-contact partial-overlap | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 8.45e-15 | 58 | 109 | 123 | – |
| abc-pairs-contact partial-overlap | manifold | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 1.57e-14 | 35 | 48 | 48 | – |
| abc-pairs-contact partial-overlap | ours | 8 | 24 | 24 | 0 | 0 | 22 | 2 | 0 | – | 1.49e-14 | 325 | 485 | 576 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 9 | 27 | 23 | 0 | 4 | 0 | 0 | 0 | degenerate triangles 2, not closed 21 | 2.00e-14 | 6894 | 18374 | 18392 | – |
| abc-pairs-contact ulp-shift | manifold | 9 | 27 | 27 | 0 | 0 | 19 | 2 | 0 | inside-out components 1, not closed 2, pinches 1, self-intersections 2 | 3.16e-14 | 63 | 159 | 161 | – |
| abc-pairs-contact ulp-shift | ours | 9 | 27 | 27 | 0 | 0 | 18 | 0 | 9 | – | 2.29e-08 | 1494 | 3315 | 3461 | 902 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 33 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 14, not closed 19 | 7.08e-14 | 8887 | 15084 | 15300 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 24 | 0 | 0 | degenerate triangles 3, not closed 3, self-intersections 6 | 1.67e-14 | 68 | 234 | 248 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 2.25e-09 | 1464 | 8319 | 16954 | 649 |
