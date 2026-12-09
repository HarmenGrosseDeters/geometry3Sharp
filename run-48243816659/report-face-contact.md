| variant | method | pairs | face contact | operations | ok | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| face-contact | cgal_epeck | 16 | 12 | 48 | 46 | 2 | 27 | 14 | 0 | not evaluated 4, pinches 1 | 1.01e-14 | 26 | 106 | – |
| face-contact | manifold | 16 | 12 | 48 | 48 | 0 | 29 | 14 | 0 | empty (inconsistent) 2, pinches 1, self-intersections 2 | 1.34e-14 | 26 | 49 | – |
| face-contact | ours | 16 | 12 | 48 | 48 | 0 | 29 | 16 | 0 | pinches 3 | 4.06e-14 | 226 | 604 | 0 |

Placements refused as inexact or failed to load: 14 of 30 cases:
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
