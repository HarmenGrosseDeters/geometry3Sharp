| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-generic | ours | 300 | 900 | 900 | 0 | 0 | 744 | 155 | 0 | empty (inconsistent) 1 | 1.72e-03 | 136 | 255 | 422 | 0 |
| abc-pairs-contact face-contact | ours | 39 | 117 | 117 | 0 | 0 | 76 | 39 | 0 | pinches 2 | 8.61e-14 | 188 | 394 | 535 | 0 |
| abc-pairs-contact mirror | ours | 48 | 144 | 144 | 0 | 0 | 109 | 1 | 0 | degenerate triangles 1, pinches 33 | 2.42e-05 | 750 | 2173 | 2917 | 425 |
| abc-pairs-contact partial-overlap | ours | 40 | 120 | 120 | 0 | 0 | 116 | 4 | 0 | – | 2.62e-11 | 176 | 330 | 402 | 0 |
| abc-pairs-contact ulp-shift | ours | 37 | 111 | 111 | 0 | 0 | 75 | 0 | 36 | – | 1.82e-08 | 888 | 4453 | 13253 | 2906 |
| abc-pairs-contact ulp-shift-few | ours | 36 | 108 | 108 | 0 | 0 | 77 | 0 | 31 | – | 3.73e-09 | 995 | 3482 | 14353 | 2158 |
| abc-pairs-self | ours | 100 | 300 | 300 | 0 | 0 | 300 | 0 | 0 | – | 1.72e-03 | 332 | 687 | 1065 | 96 |
