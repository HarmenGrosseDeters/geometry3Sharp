| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ulp-shift-few | cgal_epeck | 30 | 0 | 90 | 87 | 3 | 0 | 0 | 0 | degenerate triangles 22, not closed 65 | 3.13e-14 | 1138 | 245449 | – |
| ulp-shift-few | manifold | 30 | 0 | 90 | 90 | 0 | 64 | 5 | 0 | degenerate triangles 4, inside-out components 1, not closed 13, pinches 2, self-intersections 1 | 5.28e-14 | 78 | 250 | – |
| ulp-shift-few | ours | 30 | 0 | 90 | 90 | 0 | 60 | 0 | 30 | – | 2.78e-09 | 868 | 4467 | 694 |
