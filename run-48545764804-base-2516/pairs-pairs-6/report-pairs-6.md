| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | cgal_epeck | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 3.04e-14 | 56 | 399 | 407 | – |
| abc-pairs-contact face-contact | manifold | 8 | 24 | 24 | 0 | 0 | 15 | 8 | 0 | degenerate triangles 1 | 1.85e-14 | 31 | 39 | 46 | – |
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 1.43e-14 | 258 | 370 | 388 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 10 | 30 | 25 | 0 | 5 | 3 | 0 | 0 | degenerate triangles 21, pinches 1 | 1.95e-14 | 2327 | 9335 | 9409 | – |
| abc-pairs-contact mirror | manifold | 10 | 30 | 30 | 0 | 0 | 12 | 0 | 0 | degenerate triangles 16, pinches 2 | 9.78e-15 | 38 | 176 | 177 | – |
| abc-pairs-contact mirror | ours | 10 | 30 | 30 | 0 | 0 | 23 | 0 | 0 | pinches 7 | 9.28e-08 | 694 | 2201 | 2421 | 320 |
| abc-pairs-contact partial-overlap | cgal_epeck | 13 | 39 | 39 | 0 | 0 | 35 | 1 | 0 | degenerate triangles 3 | 3.55e-14 | 26 | 62 | 63 | – |
| abc-pairs-contact partial-overlap | manifold | 13 | 39 | 39 | 0 | 0 | 30 | 1 | 0 | degenerate triangles 8 | 5.17e-14 | 35 | 47 | 49 | – |
| abc-pairs-contact partial-overlap | ours | 13 | 39 | 39 | 0 | 0 | 38 | 1 | 0 | – | 5.91e-14 | 241 | 363 | 392 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 7 | 21 | 18 | 0 | 3 | 0 | 0 | 0 | degenerate triangles 5, not closed 13 | 1.34e-14 | 4840 | 23147 | 23147 | – |
| abc-pairs-contact ulp-shift | manifold | 7 | 21 | 21 | 0 | 0 | 14 | 1 | 0 | not closed 2, pinches 3, self-intersections 1 | 9.32e-15 | 62 | 125 | 128 | – |
| abc-pairs-contact ulp-shift | ours | 7 | 21 | 21 | 0 | 0 | 14 | 0 | 7 | – | 1.15e-08 | 1185 | 4812 | 9493 | 747 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 12 | 36 | 31 | 0 | 5 | 0 | 0 | 0 | degenerate triangles 8, not closed 23 | 2.40e-14 | 4922 | 20098 | 20159 | – |
| abc-pairs-contact ulp-shift-few | manifold | 12 | 36 | 36 | 0 | 0 | 25 | 1 | 0 | inside-out components 1, not closed 1, pinches 5, self-intersections 3 | 1.12e-14 | 61 | 200 | 207 | – |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 1.09e-08 | 1316 | 9967 | 10620 | 905 |
