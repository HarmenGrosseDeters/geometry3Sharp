| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-generic | cgal_epeck | 300 | 900 | 900 | 0 | 0 | 713 | 167 | 0 | degenerate triangles 20 | 4.04e-14 | 45 | 94 | 130 | – |
| abc-pairs-generic | manifold | 300 | 900 | 900 | 0 | 0 | 587 | 167 | 0 | degenerate triangles 146 | 9.53e-14 | 29 | 42 | 58 | – |
| abc-pairs-generic | ours | 300 | 900 | 900 | 0 | 0 | 733 | 167 | 0 | – | 1.40e-11 | 210 | 346 | 502 | 0 |
| abc-pairs-contact face-contact | cgal_epeck | 39 | 117 | 117 | 0 | 0 | 68 | 39 | 0 | degenerate triangles 9, pinches 1 | 3.04e-14 | 51 | 2300 | 4926 | – |
| abc-pairs-contact face-contact | manifold | 39 | 117 | 117 | 0 | 0 | 71 | 38 | 0 | degenerate triangles 6, empty (inconsistent) 1, self-intersections 1 | 6.37e-14 | 32 | 48 | 57 | – |
| abc-pairs-contact face-contact | ours | 39 | 117 | 117 | 0 | 0 | 77 | 39 | 0 | pinches 1 | 8.61e-14 | 251 | 577 | 1230 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 48 | 144 | 127 | 0 | 17 | 28 | 1 | 0 | degenerate triangles 94, pinches 4 | 1.96e-13 | 1336 | 8571 | 12366 | – |
| abc-pairs-contact mirror | manifold | 48 | 144 | 144 | 0 | 0 | 53 | 1 | 0 | degenerate triangles 77, not closed 5, pinches 6, self-intersections 2 | 2.62e-14 | 50 | 312 | 351 | – |
| abc-pairs-contact mirror | ours | 48 | 144 | 144 | 0 | 0 | 110 | 1 | 0 | pinches 33 | 2.42e-05 | 792 | 1921 | 2421 | 425 |
| abc-pairs-contact partial-overlap | cgal_epeck | 40 | 120 | 120 | 0 | 0 | 105 | 4 | 0 | degenerate triangles 11 | 3.62e-14 | 40 | 126 | 277 | – |
| abc-pairs-contact partial-overlap | manifold | 40 | 120 | 120 | 0 | 0 | 92 | 4 | 0 | degenerate triangles 24 | 5.17e-14 | 32 | 46 | 53 | – |
| abc-pairs-contact partial-overlap | ours | 40 | 120 | 120 | 0 | 0 | 116 | 4 | 0 | – | 1.95e-11 | 252 | 418 | 555 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 37 | 111 | 97 | 0 | 14 | 0 | 0 | 0 | degenerate triangles 15, not closed 82 | 6.05e-14 | 4801 | 23110 | 25705 | – |
| abc-pairs-contact ulp-shift | manifold | 37 | 111 | 111 | 0 | 0 | 80 | 8 | 0 | inside-out components 2, not closed 11, pinches 4, self-intersections 6 | 9.70e-14 | 64 | 176 | 189 | – |
| abc-pairs-contact ulp-shift | ours | 37 | 111 | 111 | 0 | 0 | 74 | 0 | 37 | – | 2.29e-08 | 1217 | 4786 | 10826 | 3304 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 36 | 108 | 96 | 0 | 12 | 0 | 0 | 0 | degenerate triangles 36, not closed 60 | 1.87e-13 | 4948 | 19241 | 20159 | – |
| abc-pairs-contact ulp-shift-few | manifold | 36 | 108 | 108 | 0 | 0 | 73 | 3 | 0 | degenerate triangles 7, inside-out components 1, not closed 6, pinches 6, self-intersections 12 | 2.72e-13 | 64 | 254 | 276 | – |
| abc-pairs-contact ulp-shift-few | ours | 36 | 108 | 108 | 0 | 0 | 76 | 0 | 32 | – | 1.09e-08 | 1296 | 5323 | 17426 | 2108 |
| abc-pairs-self | cgal_epeck | 100 | 300 | 300 | 0 | 0 | 57 | 0 | 0 | degenerate triangles 243 | 6.90e-14 | 184 | 377 | 468 | – |
| abc-pairs-self | manifold | 100 | 300 | 300 | 0 | 0 | 58 | 0 | 0 | degenerate triangles 242 | 8.10e-14 | 50 | 115 | 246 | – |
| abc-pairs-self | ours | 100 | 300 | 300 | 0 | 0 | 300 | 0 | 0 | – | 4.58e-06 | 428 | 816 | 1205 | 98 |
