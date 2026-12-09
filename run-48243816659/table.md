| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| face-contact | cgal_epeck | 16 | 12 | 48 | 46 | 2 | 27 | 14 | 0 | not evaluated 4, pinches 1 | 1.01e-14 | 26 | 106 | – |
| face-contact | manifold | 16 | 12 | 48 | 48 | 0 | 29 | 14 | 0 | empty (inconsistent) 2, pinches 1, self-intersections 2 | 1.34e-14 | 26 | 49 | – |
| face-contact | ours | 16 | 12 | 48 | 48 | 0 | 29 | 16 | 0 | pinches 3 | 4.06e-14 | 226 | 604 | 0 |
| partial-overlap | cgal_epeck | 18 | 5 | 54 | 54 | 0 | 44 | 3 | 0 | degenerate triangles 6, pinches 1 | 1.13e-14 | 41 | 597 | – |
| partial-overlap | manifold | 18 | 5 | 54 | 54 | 0 | 32 | 3 | 0 | degenerate triangles 19 | 2.31e-14 | 28 | 49 | – |
| partial-overlap | ours | 18 | 5 | 54 | 54 | 0 | 50 | 3 | 0 | pinches 1 | 3.52e-12 | 228 | 552 | 0 |
| ulp-shift | cgal_epeck | 30 | 0 | 90 | 84 | 6 | 0 | 0 | 0 | degenerate triangles 20, not closed 64 | 1.12e-14 | 1302 | 7827 | – |
| ulp-shift | manifold | 30 | 0 | 90 | 90 | 0 | 70 | 4 | 0 | degenerate triangles 3, not closed 7, pinches 3, self-intersections 3 | 2.38e-13 | 52 | 269 | – |
| ulp-shift | ours | 30 | 0 | 90 | 90 | 0 | 59 | 0 | 30 | degenerate triangles 1 | 2.74e-09 | 1056 | 5661 | 1143 |
| ulp-shift-few | cgal_epeck | 30 | 0 | 90 | 87 | 3 | 0 | 0 | 0 | degenerate triangles 22, not closed 65 | 3.13e-14 | 1138 | 245449 | – |
| ulp-shift-few | manifold | 30 | 0 | 90 | 90 | 0 | 64 | 5 | 0 | degenerate triangles 4, inside-out components 1, not closed 13, pinches 2, self-intersections 1 | 5.28e-14 | 78 | 250 | – |
| ulp-shift-few | ours | 30 | 0 | 90 | 90 | 0 | 60 | 0 | 30 | – | 2.78e-09 | 868 | 4467 | 694 |
| mirror | cgal_epeck | 25 | 0 | 75 | 66 | 9 | 19 | 1 | 0 | degenerate triangles 43, pinches 3 | 2.14e-13 | 190 | 4277 | – |
| mirror | manifold | 25 | 0 | 75 | 75 | 0 | 24 | 1 | 0 | degenerate triangles 45, inside-out components 1, not closed 2, pinches 1, self-intersections 1 | 1.51e-14 | 48 | 272 | – |
| mirror | ours | 25 | 0 | 75 | 75 | 0 | 54 | 1 | 0 | pinches 20 | 1.30e-07 | 377 | 2882 | 97 |

Placements refused as inexact or failed to load: 31 of 150 cases:
- face-contact_p0000_88616+92837: RuntimeError('inexact transform: contact shift not exact')
- face-contact_p0002_37282+985160: RuntimeError('inexact transform: translation not exact')
- face-contact_p0006_196191+490704: RuntimeError('inexact transform: translation not exact')
- face-contact_p0008_136634+84320: RuntimeError('inexact transform: translation not exact')
- face-contact_p0009_75119+702419: RuntimeError('inexact transform: translation not exact')
- face-contact_p0013_925244+65149: RuntimeError('inexact transform: contact shift not exact')
- face-contact_p0014_236173+43650: RuntimeError('inexact transform: translation not exact')
- face-contact_p0018_211915+117525: RuntimeError('inexact transform: translation not exact')
- face-contact_p0020_428603+40448: RuntimeError('inexact transform: translation not exact')
- face-contact_p0022_100339+40051: RuntimeError('inexact transform: translation not exact')
- face-contact_p0024_81148+73427: RuntimeError('inexact transform: translation not exact')
- face-contact_p0025_47748+985160: RuntimeError('inexact transform: translation not exact')
- face-contact_p0028_113862+59228: RuntimeError('inexact transform: contact shift not exact')
- face-contact_p0029_242305+178193: RuntimeError('inexact transform: translation not exact')
- mirror_p0000_509309+509309: RuntimeError('inexact transform: mirror not exact')
- mirror_p0002_78976+78976: RuntimeError('inexact transform: mirror not exact')
- mirror_p0026_1482988+1482988: RuntimeError('inexact transform: mirror not exact')
- mirror_p0028_350276+350276: RuntimeError('inexact transform: mirror not exact')
- mirror_p0029_71712+71712: RuntimeError('inexact transform: mirror not exact')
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
