| class | method | pairs | operations | ok | rejected | failed / crash / timeout | clean | empty (volume-consistent) | empty, removed by rounding | unclean | max volume error | median ms | p95 ms | max ms | removed components |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abc-pairs-generic | ours | 300 | 900 | 900 | 0 | 0 | 733 | 167 | 0 | – | 1.40e-11 | 227 | 408 | 563 | 0 |
| abc-pairs-contact face-contact | ours | 39 | 117 | 117 | 0 | 0 | 77 | 39 | 0 | pinches 1 | 8.61e-14 | 320 | 716 | 920 | 0 |
| abc-pairs-contact mirror | ours | 48 | 144 | 144 | 0 | 0 | 110 | 1 | 0 | pinches 33 | 2.42e-05 | 1026 | 2726 | 3484 | 425 |
| abc-pairs-contact partial-overlap | ours | 40 | 120 | 120 | 0 | 0 | 116 | 4 | 0 | – | 1.95e-11 | 322 | 512 | 623 | 0 |
| abc-pairs-contact ulp-shift | ours | 37 | 111 | 111 | 0 | 0 | 74 | 0 | 37 | – | 2.29e-08 | 1576 | 7621 | 25648 | 3304 |
| abc-pairs-contact ulp-shift-few | ours | 36 | 108 | 108 | 0 | 0 | 76 | 0 | 32 | – | 1.09e-08 | 1492 | 7714 | 25700 | 2108 |
| abc-pairs-self | ours | 100 | 300 | 300 | 0 | 0 | 300 | 0 | 0 | – | 4.58e-06 | 510 | 969 | 1494 | 98 |
