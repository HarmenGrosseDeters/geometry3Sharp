| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 9 | 27 | 27 | 0 | 0 | 17 | 9 | 0 | degenerate triangles 1 | 1.66e-14 | 57 | 4883 | 4926 | – |
| abc-pairs-contact face-contact | manifold | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 6.37e-14 | 41 | 55 | 57 | – |
| abc-pairs-contact face-contact | ours | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 8.61e-14 | 305 | 1039 | 1230 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 12 | 36 | 34 | 0 | 2 | 11 | 0 | 0 | degenerate triangles 21, pinches 2 | 3.52e-14 | 1756 | 5681 | 5951 | – |
| abc-pairs-contact mirror | manifold | 12 | 36 | 36 | 0 | 0 | 14 | 0 | 0 | degenerate triangles 18, not closed 1, pinches 2, self-intersections 1 | 1.51e-14 | 58 | 219 | 226 | – |
| abc-pairs-contact mirror | ours | 12 | 36 | 36 | 0 | 0 | 29 | 0 | 0 | pinches 7 | 4.15e-09 | 965 | 1486 | 1711 | 2 |
| abc-pairs-contact partial-overlap | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 8.45e-15 | 59 | 105 | 119 | – |
| abc-pairs-contact partial-overlap | manifold | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 1.57e-14 | 40 | 52 | 53 | – |
| abc-pairs-contact partial-overlap | ours | 8 | 24 | 24 | 0 | 0 | 22 | 2 | 0 | – | 1.49e-14 | 322 | 490 | 555 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 9 | 27 | 23 | 0 | 4 | 0 | 0 | 0 | degenerate triangles 2, not closed 21 | 2.00e-14 | 7622 | 19305 | 19451 | – |
| abc-pairs-contact ulp-shift | manifold | 9 | 27 | 27 | 0 | 0 | 19 | 2 | 0 | inside-out components 1, not closed 2, pinches 1, self-intersections 2 | 3.16e-14 | 68 | 178 | 179 | – |
| abc-pairs-contact ulp-shift | ours | 9 | 27 | 27 | 0 | 0 | 18 | 0 | 9 | – | 2.29e-08 | 1611 | 3515 | 3666 | 902 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 33 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 14, not closed 19 | 7.08e-14 | 9229 | 16141 | 16187 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 24 | 0 | 0 | degenerate triangles 3, not closed 3, self-intersections 6 | 1.68e-14 | 72 | 270 | 276 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 2.25e-09 | 1469 | 8614 | 17426 | 649 |
