| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| partial-overlap | cgal_epeck | 18 | 5 | 54 | 54 | 0 | 44 | 3 | 0 | degenerate triangles 6, pinches 1 | 1.13e-14 | 41 | 597 | – |
| partial-overlap | manifold | 18 | 5 | 54 | 54 | 0 | 32 | 3 | 0 | degenerate triangles 19 | 2.31e-14 | 28 | 49 | – |
| partial-overlap | ours | 18 | 5 | 54 | 54 | 0 | 50 | 3 | 0 | pinches 1 | 3.52e-12 | 228 | 552 | 0 |

Placements refused as inexact or failed to load: 12 of 30 cases:
- partial-overlap_p0001_91452+73413: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0002_121868+200963: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0003_814670+77336: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0006_248189+132536: RuntimeError('inexact transform: contact shift not exact')
- partial-overlap_p0009_107439+514852: RuntimeError('inexact transform: embedding depth not exact')
- partial-overlap_p0011_92836+49546: RuntimeError('inexact transform: embedding depth not exact')
- partial-overlap_p0012_96076+101620: RuntimeError('inexact transform: embedding depth not exact')
- partial-overlap_p0023_44397+54467: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0024_78738+38261: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0026_126283+635751: RuntimeError('inexact transform: translation not exact')
- partial-overlap_p0027_1454388+43932: RuntimeError('inexact transform: embedding depth not exact')
- partial-overlap_p0028_472179+76057: RuntimeError('inexact transform: translation not exact')
