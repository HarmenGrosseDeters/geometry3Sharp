| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-contact face-contact | ours | 8 | 24 | 24 | 0 | 0 | 16 | 8 | 0 | – | 1.14e-14 | 188 | 583 | 628 | 0 |
| abc-pairs-contact mirror | ours | 10 | 30 | 30 | 0 | 0 | 22 | 0 | 0 | degenerate triangles 1, pinches 7 | 1.16e-07 | 605 | 1877 | 1924 | 334 |
| abc-pairs-contact partial-overlap | ours | 13 | 39 | 39 | 0 | 0 | 38 | 1 | 0 | – | 2.01e-11 | 164 | 270 | 295 | 0 |
| abc-pairs-contact ulp-shift | ours | 7 | 21 | 21 | 0 | 0 | 15 | 0 | 6 | – | 7.81e-09 | 1190 | 2505 | 2671 | 585 |
| abc-pairs-contact ulp-shift-few | ours | 12 | 36 | 36 | 0 | 0 | 26 | 0 | 10 | – | 5.46e-10 | 938 | 3191 | 3362 | 499 |
