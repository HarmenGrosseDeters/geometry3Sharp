# P1 probe (#1047, sign-preserving rounding) - never merged

Tools behind docs/research/SIGN_PRESERVING_ROUNDING_1047.md. This branch sits on the sign-potential spike head
(d1b5bd2) and is never merged.

- `P1Dump.cs` (one directory up): with `BOOLCMP_P1_DUMP=<dir>`, `profile` writes per run the final rounded mesh, the
  exact homogeneous point of every output vertex and the library's quality counts as JSON. Off by default; the hash with
  and without the dump is the same (canary 1).
- `e1/`: small configurations. `z3_f1.py` (one movable vertex, two walls, Z3 over bit-vectors), `analyse_f1.py` and
  `exact_check.py` (exact re-check of Z3 models, NZ_k / NC_k counts, Steiner fix), `sandwich.py` and
  `sandwich_scaled.py` (procedural case with a known answer, wall extent scaled), `z3_f2.py` (H-Z3 as a Z3 query, did not
  finish in 3000 s) and `hz3_random.py` (H-Z3 as a randomized exact search).
- `e2/`: `e2.py` reads the dumps plus the case inputs and reports remaining defects (own exact count against the
  library's), S terms split by exact zero (E2a), degenerate triangles split into exact slivers and rounding-made (E2b),
  and per stuck group the NZ_k and NC_k searches with the environment at its current doubles (E2c). `canary.py` runs the
  same search on two procedural cases with known answers.

Inputs and dumps hold geometry and stay local; no mesh files are committed.
