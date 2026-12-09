| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 9 | 27 | 27 | 0 | 0 | 17 | 9 | 0 | degenerate triangles 1 | 1.66e-14 | 36 | 3055 | 3086 | – |
| abc-pairs-contact face-contact | manifold | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 6.37e-14 | 33 | 41 | 42 | – |
| abc-pairs-contact face-contact | ours | 9 | 27 | 27 | 0 | 0 | 18 | 9 | 0 | – | 8.61e-14 | 182 | 630 | 661 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 12 | 36 | 34 | 0 | 2 | 11 | 0 | 0 | degenerate triangles 21, pinches 2 | 3.52e-14 | 1058 | 3632 | 3676 | – |
| abc-pairs-contact mirror | manifold | 12 | 36 | 36 | 0 | 0 | 14 | 0 | 0 | degenerate triangles 18, not closed 1, pinches 2, self-intersections 1 | 1.51e-14 | 47 | 144 | 150 | – |
| abc-pairs-contact mirror | ours | 12 | 36 | 36 | 0 | 0 | 29 | 0 | 0 | pinches 7 | 4.15e-09 | 570 | 786 | 819 | 2 |
| abc-pairs-contact partial-overlap | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 8.45e-15 | 36 | 68 | 71 | – |
| abc-pairs-contact partial-overlap | manifold | 8 | 24 | 24 | 0 | 0 | 20 | 2 | 0 | degenerate triangles 2 | 1.57e-14 | 33 | 43 | 46 | – |
| abc-pairs-contact partial-overlap | ours | 8 | 24 | 24 | 0 | 0 | 22 | 2 | 0 | – | 1.49e-14 | 180 | 264 | 315 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 9 | 27 | 23 | 0 | 4 | 0 | 0 | 0 | degenerate triangles 2, not closed 21 | 2.00e-14 | 4438 | 11659 | 11856 | – |
| abc-pairs-contact ulp-shift | manifold | 9 | 27 | 27 | 0 | 0 | 19 | 2 | 0 | inside-out components 1, not closed 2, pinches 1, self-intersections 2 | 3.16e-14 | 55 | 118 | 120 | – |
| abc-pairs-contact ulp-shift | ours | 9 | 27 | 27 | 0 | 0 | 18 | 0 | 9 | – | 2.29e-08 | 897 | 3296 | 3951 | 902 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 33 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 14, not closed 19 | 7.08e-14 | 5443 | 9372 | 9391 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 24 | 0 | 0 | degenerate triangles 3, not closed 3, self-intersections 6 | 1.67e-14 | 59 | 167 | 179 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 2.25e-09 | 791 | 5820 | 10801 | 649 |
