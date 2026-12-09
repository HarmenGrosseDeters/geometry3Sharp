| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ulp-shift | cgal_epeck | 30 | 0 | 90 | 84 | 6 | 0 | 0 | 0 | degenerate triangles 20, not closed 64 | 1.12e-14 | 1302 | 7827 | – |
| ulp-shift | manifold | 30 | 0 | 90 | 90 | 0 | 70 | 4 | 0 | degenerate triangles 3, not closed 7, pinches 3, self-intersections 3 | 2.38e-13 | 52 | 269 | – |
| ulp-shift | ours | 30 | 0 | 90 | 90 | 0 | 59 | 0 | 30 | degenerate triangles 1 | 2.74e-09 | 1056 | 5661 | 1143 |
