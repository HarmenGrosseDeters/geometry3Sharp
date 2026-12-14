| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 1.14e-14 | 168 | 506 | 520 | 0 |
| abc-pairs-contact mirror | ours | 10 | 30 | 30 | 0 | 0 | 22 | 0 | 0 | degenerate triangles 1, pinches 7 | 1.16e-07 | 522 | 1738 | 1879 | 334 |
| abc-pairs-contact partial-overlap | ours | 13 | 39 | 39 | 0 | 0 | 38 | 1 | 0 | – | 2.01e-11 | 149 | 233 | 252 | 0 |
| abc-pairs-contact ulp-shift | ours | 7 | 21 | 21 | 0 | 0 | 15 | 0 | 6 | – | 7.81e-09 | 1146 | 2706 | 2828 | 585 |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 5.46e-10 | 838 | 3149 | 3284 | 499 |
