| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 14 | 42 | 42 | 0 | 0 | 23 | 14 | 0 | degenerate triangles 4, pinches 1 | 1.39e-14 | 38 | 277 | 313 | – |
| abc-pairs-contact face-contact | manifold | 14 | 42 | 42 | 0 | 0 | 24 | 13 | 0 | degenerate triangles 3, empty (inconsistent) 1, self-intersections 1 | 5.66e-14 | 32 | 41 | 51 | – |
| abc-pairs-contact face-contact | ours | 14 | 42 | 42 | 0 | 0 | 27 | 14 | 0 | pinches 1 | 7.04e-14 | 180 | 317 | 360 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 15 | 45 | 38 | 0 | 7 | 5 | 0 | 0 | degenerate triangles 32, pinches 1 | 4.13e-14 | 1004 | 8313 | 8525 | – |
| abc-pairs-contact mirror | manifold | 15 | 45 | 45 | 0 | 0 | 15 | 0 | 0 | degenerate triangles 24, not closed 4, pinches 2 | 2.62e-14 | 48 | 317 | 333 | – |
| abc-pairs-contact mirror | ours | 15 | 45 | 45 | 0 | 0 | 33 | 0 | 0 | pinches 12 | 2.42e-05 | 730 | 1993 | 2281 | 51 |
| abc-pairs-contact partial-overlap | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.03e-14 | 25 | 96 | 98 | – |
| abc-pairs-contact partial-overlap | manifold | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.47e-14 | 30 | 37 | 38 | – |
| abc-pairs-contact partial-overlap | ours | 8 | 24 | 24 | 0 | 0 | 23 | 1 | 0 | – | 1.09e-14 | 203 | 278 | 302 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 8 | 24 | 21 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 3, not closed 18 | 1.99e-14 | 2129 | 11829 | 12108 | – |
| abc-pairs-contact ulp-shift | manifold | 8 | 24 | 24 | 0 | 0 | 16 | 1 | 0 | inside-out components 1, not closed 5, self-intersections 1 | 2.98e-14 | 82 | 138 | 143 | – |
| abc-pairs-contact ulp-shift | ours | 8 | 24 | 24 | 0 | 0 | 16 | 0 | 8 | – | 3.62e-11 | 969 | 2600 | 2609 | 884 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 5 | 15 | 13 | 0 | 2 | 0 | 0 | 0 | degenerate triangles 6, not closed 7 | 1.41e-14 | 2255 | 6883 | 6883 | – |
| abc-pairs-contact ulp-shift-few | manifold | 5 | 15 | 15 | 0 | 0 | 10 | 1 | 0 | degenerate triangles 2, self-intersections 2 | 5.85e-15 | 96 | 126 | 126 | – |
| abc-pairs-contact ulp-shift-few | ours | 5 | 15 | 15 | 0 | 0 | 10 | 0 | 5 | – | 7.20e-12 | 788 | 1425 | 1425 | 140 |
