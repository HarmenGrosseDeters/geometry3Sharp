| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| mirror | cgal_epeck | 25 | 0 | 75 | 66 | 9 | 19 | 1 | 0 | degenerate triangles 43, pinches 3 | 2.14e-13 | 190 | 4277 | – |
| mirror | manifold | 25 | 0 | 75 | 75 | 0 | 24 | 1 | 0 | degenerate triangles 45, inside-out components 1, not closed 2, pinches 1, self-intersections 1 | 1.51e-14 | 48 | 272 | – |
| mirror | ours | 25 | 0 | 75 | 75 | 0 | 54 | 1 | 0 | pinches 20 | 1.30e-07 | 377 | 2882 | 97 |

Placements refused as inexact or failed to load: 5 of 30 cases:
- mirror_p0000_509309+509309: RuntimeError('inexact transform: mirror not exact')
- mirror_p0002_78976+78976: RuntimeError('inexact transform: mirror not exact')
- mirror_p0026_1482988+1482988: RuntimeError('inexact transform: mirror not exact')
- mirror_p0028_350276+350276: RuntimeError('inexact transform: mirror not exact')
- mirror_p0029_71712+71712: RuntimeError('inexact transform: mirror not exact')
