| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-generic | ours | 300 | 900 | 900 | 0 | 0 | 733 | 167 | 0 | – | 1.40e-11 | 204 | 363 | 476 | 0 |
| abc-pairs-contact face-contact | ours | 39 | 117 | 117 | 0 | 0 | 77 | 39 | 0 | pinches 1 | 8.61e-14 | 245 | 687 | 911 | 0 |
| abc-pairs-contact mirror | ours | 48 | 144 | 144 | 0 | 0 | 110 | 1 | 0 | pinches 33 | 2.42e-05 | 860 | 2314 | 2800 | 425 |
| abc-pairs-contact partial-overlap | ours | 40 | 120 | 120 | 0 | 0 | 116 | 4 | 0 | – | 1.95e-11 | 256 | 450 | 598 | 0 |
| abc-pairs-contact ulp-shift | ours | 37 | 111 | 111 | 0 | 0 | 74 | 0 | 37 | – | 2.29e-08 | 1365 | 7212 | 25063 | 3304 |
| abc-pairs-contact ulp-shift-few | ours | 36 | 108 | 108 | 0 | 0 | 76 | 0 | 32 | – | 1.09e-08 | 1278 | 6629 | 19563 | 2108 |
| abc-pairs-self | ours | 100 | 300 | 300 | 0 | 0 | 300 | 0 | 0 | – | 4.58e-06 | 400 | 735 | 995 | 98 |
