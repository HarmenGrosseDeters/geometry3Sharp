| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-generic | cgal_epeck | 300 | 900 | 900 | 0 | 0 | 713 | 167 | 0 | degenerate triangles 20 | 4.04e-14 | 50 | 105 | 158 | – |
| abc-pairs-generic | manifold | 300 | 900 | 900 | 0 | 0 | 587 | 167 | 0 | degenerate triangles 146 | 9.53e-14 | 30 | 47 | 59 | – |
| abc-pairs-generic | ours | 300 | 900 | 900 | 0 | 0 | 733 | 167 | 0 | – | 1.40e-11 | 223 | 410 | 556 | 0 |
| abc-pairs-contact face-contact | cgal_epeck | 39 | 117 | 117 | 0 | 0 | 68 | 39 | 0 | degenerate triangles 9, pinches 1 | 3.04e-14 | 61 | 2348 | 4669 | – |
| abc-pairs-contact face-contact | manifold | 39 | 117 | 117 | 0 | 0 | 71 | 38 | 0 | degenerate triangles 6, empty (inconsistent) 1, self-intersections 1 | 6.40e-14 | 30 | 46 | 51 | – |
| abc-pairs-contact face-contact | ours | 39 | 117 | 117 | 0 | 0 | 77 | 39 | 0 | pinches 1 | 8.61e-14 | 289 | 673 | 1150 | 0 |
| abc-pairs-contact mirror | cgal_epeck | 48 | 144 | 127 | 0 | 17 | 28 | 1 | 0 | degenerate triangles 94, pinches 4 | 1.96e-13 | 1375 | 10663 | 12910 | – |
| abc-pairs-contact mirror | manifold | 48 | 144 | 144 | 0 | 0 | 53 | 1 | 0 | degenerate triangles 77, not closed 5, pinches 6, self-intersections 2 | 2.62e-14 | 48 | 346 | 406 | – |
| abc-pairs-contact mirror | ours | 48 | 144 | 144 | 0 | 0 | 110 | 1 | 0 | pinches 33 | 2.42e-05 | 976 | 2234 | 2779 | 425 |
| abc-pairs-contact partial-overlap | cgal_epeck | 40 | 120 | 120 | 0 | 0 | 105 | 4 | 0 | degenerate triangles 11 | 3.62e-14 | 42 | 135 | 283 | – |
| abc-pairs-contact partial-overlap | manifold | 40 | 120 | 120 | 0 | 0 | 92 | 4 | 0 | degenerate triangles 24 | 5.13e-14 | 32 | 46 | 50 | – |
| abc-pairs-contact partial-overlap | ours | 40 | 120 | 120 | 0 | 0 | 116 | 4 | 0 | – | 1.95e-11 | 288 | 455 | 620 | 0 |
| abc-pairs-contact ulp-shift | cgal_epeck | 37 | 111 | 97 | 0 | 14 | 0 | 0 | 0 | degenerate triangles 15, not closed 82 | 6.05e-14 | 4677 | 25530 | 31554 | – |
| abc-pairs-contact ulp-shift | manifold | 37 | 111 | 111 | 0 | 0 | 80 | 8 | 0 | inside-out components 2, not closed 11, pinches 4, self-intersections 6 | 9.70e-14 | 63 | 183 | 215 | – |
| abc-pairs-contact ulp-shift | ours | 37 | 111 | 111 | 0 | 0 | 74 | 0 | 37 | – | 2.29e-08 | 1400 | 4932 | 12387 | 3304 |
| abc-pairs-contact ulp-shift-few | cgal_epeck | 36 | 108 | 96 | 0 | 12 | 0 | 0 | 0 | degenerate triangles 36, not closed 60 | 1.87e-13 | 5548 | 19822 | 21771 | – |
| abc-pairs-contact ulp-shift-few | manifold | 36 | 108 | 108 | 0 | 0 | 73 | 3 | 0 | degenerate triangles 7, inside-out components 1, not closed 6, pinches 6, self-intersections 12 | 2.72e-13 | 68 | 231 | 311 | – |
| abc-pairs-contact ulp-shift-few | ours | 36 | 108 | 108 | 0 | 0 | 76 | 0 | 32 | – | 1.09e-08 | 1394 | 5214 | 16954 | 2108 |
| abc-pairs-self | cgal_epeck | 100 | 300 | 300 | 0 | 0 | 57 | 0 | 0 | degenerate triangles 243 | 6.90e-14 | 189 | 406 | 543 | – |
| abc-pairs-self | manifold | 100 | 300 | 300 | 0 | 0 | 58 | 0 | 0 | degenerate triangles 242 | 8.10e-14 | 54 | 131 | 236 | – |
| abc-pairs-self | ours | 100 | 300 | 300 | 0 | 0 | 300 | 0 | 0 | – | 4.58e-06 | 496 | 959 | 1499 | 98 |
