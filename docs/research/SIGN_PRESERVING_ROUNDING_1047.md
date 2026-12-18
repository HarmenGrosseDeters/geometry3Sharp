# Sign-preserving rounding of a stuck group (#1047, lane P1)

Lane P1 of [#1047](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1047), 2026-12-18. Research note only: no
library change. Pre-registration: #1047 comment `7823941114`; background census and P-L2 controls: comments `7814385489`,
`7817911042` (`NEAR_COPLANAR_ROUNDING_DESIGN.md` on PR #3001) and `7823619327`. Probe tools: branch
`claude/p1-sign-preserving-probe`, commit `f58f827` (draft PR
[#3058](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3058), never merged), built on the P-L2 spike head
`d1b5bd2a3ef6b392cc1feae298927ec8cf00bff6` (`claude/project-thread-j5evzx-signpotential`). Inputs and dumps stay local.

**Answer in short.** No.
- Keeping *every* sign, zeros included (`SP_k`), fails whenever a non-double vertex lies on three independent
  fixed-corner planes (Lemma 1).
- Keeping every *non-zero* sign (`NZ_k`) holds in `4 / 69` decidable stuck groups (`5.8 %`, H-P1), and **`0 / 69`** also
  avoid degenerate triangles; unary failures hit already-moved *environment* vertices (`pinned_by_fixed = 0` everywhere).
- For `NC_k` (no crossing, no degenerate), a procedural sandwich fails for `k <= 4` with escape growing with wall size
  (C2), and one displaced Steiner vertex per wall fails to restore `NZ_1` (H-Z2 **killed**).
- Real stuck groups split into exact-sliver / deep-crossing groups (`NC_4` provably infeasible) and `26 / 61` `42327`
  groups (`27 / 61` at `k <= 2`) where a clean `NC` state **exists within 1–2 ulps of exact vertices** while `NZ_4`
  fails on all `27`. An `S`-veto (P-L2) blocks both sliver contractions (`12 / 12` exact slivers, E2b) and those `27`
  `NC` states, while greedy moves miss joint assignments (H-Z3).

## 1. Question and definitions

`ExactMeshBoolean` produces exact rational vertex positions `v`; rounding maps each `v` to a double triple `r(v)`, while
input vertices are already doubles and stay fixed. A *stuck group* is a connected component (via shared vertex ids) of
output triangles that still intersect or fall below the degenerate-area threshold after `MeshRoundingRepair` (#1047
comment `7814385489`). Vertices outside the group stay at their post-repair doubles (locality caveat in section 6).

- **Relevant quadruples:** for every box-overlapping output triangle pair `(t, u)` (`near(box)` on the P-L2 spike) with
  `t` in the group and `u` in the group or its neighbourhood, every `4` distinct corners of `t` and `u`: `6`
  vertex-plane and `9` edge-edge `orient3d` predicates when disjoint, plus the opposite-edge `orient3d` when sharing one
  corner. (The P-L2 potential `S` sums only the vertex-plane subset; E2a measures `S` directly.) A quadruple is
  *movable* if it contains at least one non-input group vertex.
- **Box `k`:** each movable vertex takes `(2k + 1)^3` candidates within `k` `nextafter` steps per axis of its rounded
  exact coordinates.
- **`SP_k`:** some assignment in box `k` preserves every relevant `orient3d` sign, zeros included.
- **`NZ_k`:** some assignment in box `k` preserves every *non-zero* relevant sign, with no crossing and no collinear
  triangle (exact zeros may take either sign).
- **`NC_k`:** some assignment in box `k` has no pair defect (intersection outside shared corners) on relevant pairs and
  no group triangle with `area < 1e-12 * D^2` (`D` the mesh bounding-box diagonal): `MeshRoundingRepair`'s own target.

## 2. Claims

- **C1 (zeros).** `SP_k` fails for all `k` whenever a group has a non-double vertex `v` whose zero relevant quadruples
  with three fixed corners span three independent planes (*section 3.1; real incidence, 3.5*).
- **C2 (non-local escape).** Valid exact configurations with one movable vertex exist where `NZ_k` fails for all `k`,
  `NC_k` fails for `k <= 4`, and the minimum escape distance scales linearly with wall extent (*section 3.3*).
- **C3 (real groups).** On stuck groups of today's repair, `NZ_4` holds in `< 20 %` of decidable groups (`4 / 69 =
  5.8 %`, H-P1), and `0 / 69` satisfy `NZ_4` and `NC_4` together; yet `NC_1` holds on `>= 26 / 61` decidable groups of
  `42327` (*section 3.5*).
- **C4 (single-vertex traps).** With two movable vertices, nearest rounding can be a strict local minimum of the flip
  count under all single-vertex moves in `box_1` even when a joint `box_1` move gives zero flips and zero crossings
  (*section 3.4*).

## 3. Argument, Z3 search and real-case tests

### 3.1 Lemma 1: three independent fixed-plane zeros force `r(v) = v`

Let `v` be the transverse intersection of an input edge `a1a2` of `A` with an input triangle `b = (b1, b2, b3)` of `B`,
and let `c, d` be opposite input corners of two non-coplanar `A` triangles on `a1a2`. If output pieces around `v` keep
those corners so `(b1, b2, b3, v)`, `(a1, a2, c, v)` and `(a1, a2, d, v)` are relevant, all three have exact
`orient3d = 0`. Preserving them restricts `r(v)` to three fixed double planes whose unique intersection is `v`, forcing
`r(v) = v` — impossible when `v` is not a double. ∎

Where seam triangulation subdivides `b` so local pairs around `v` hold other new vertices instead of `(b1, b2, b3)`,
the single-pair hypothesis does not fire (`lemma1_count.py`, section 3.5); globally across `b`'s sub-triangles, keeping
all coplanar zeros without collapsing triangles still propagates `b`'s plane from `(b1, b2, b3)` to `v`.

### 3.2 Convex single-vertex cells vs multilinear coupling

For one movable vertex `p`, `orient3d(a, b, c, p) > 0` is an open half-space, so its `NZ` region is an open convex
polyhedron around `v`; `NZ_k` fails iff that polyhedron misses `box_k`. For two or more movable vertices, `orient3d` is
multilinear and non-convex, so coordinate sections can stall while a joint move succeeds.

### 3.3 E1: small configurations (`benchmarks/BooleanComparison/p1probe/e1/`)

Grid `Z^3` scaled by `N = 16` (one binade), fixed corners in `[-3, 3]^3`, rational movable vertices inside unit cells.
Every Z3 bit-vector model is re-checked in independent exact integer code (`exact_check.py`, `analyse_f1.py`).

| Family & command (on `f58f827`) | Query | Result |
|---|---|---|
| F1 (`python3 z3_f1.py`): 1 movable vertex, 2 walls | valid exact, `NZ_k` infeasible | SAT at `k = 1` (`68 s`), `k = 2` (`279 s`); non-parallel `k = 1` SAT (`107 s`). `analyse_f1.py`: `NZ_1,2,4 = 0`; `NC` feasible on `20 / 95 / 567` and `17 / 76 / 433` of `27 / 125 / 729` |
| Sandwich (`python3 sandwich.py`): `P = (1/4, 1/4, 1/4)` between `z = 0, 1` | procedural canary | `NZ_k = 0` for all `k` (`pinned_by_fixed = 1`); `NC_1 = 0`, `NC_2 = 8` |
| Scaled sandwich (`python3 sandwich_scaled.py`), extent `s in {1, 2, 4, 8}` | `NC_k` at `k = 1 / 2 / 4` | `s = 1`: `0 / 8 / 56`; `s = 2`: `0 / 0 / 24`; `s = 4`: `0 / 0 / 0`; `s = 8`: `0 / 0 / 0` (`NZ = 0` throughout) |

Over the `[-3s, 3s]^2` wall overlap, every integer `z` either touches `z in {0, 1}` or crosses one wall, so escaping
without crossings requires stepping past the lateral rim at distance `Theta(s)`. This confirms **H-Z1** at `s >= 4` (C2).

**H-Z2 killed (canary 3 Steiner prediction falsified).** Splitting each pinning wall at the projection of `P` and
moving the Steiner vertex one grid step away (`steiner_fix`) fails on the sandwich (`fixed: False`) and F1 model 2
(inapplicable on model 1): a `1`-step lift over span `3` leaves three tilted sub-planes that still exclude `box_1` or
pierce incident edges. Canary 3's other two checks passed (`python3 canary.py`: sandwich `NZ_k` infeasible; two points
in one free cell `NZ_1` feasible).

### 3.4 E1: single-vertex traps (`z3_f2.py`, `hz3_random.py`, `hz3_verify.py`)

Family F2 (`T1 = (P1, A0, A1)`, `T2 = (P2, A2, A3)`, wall `W`, `k = 1`). `z3_f2.py` timed out at `3,000 s`; exact
random sampling (`python3 hz3_random.py <seed> 200000`, seeds `11, 12, 13`) tested `600,000` draws: `148,825` valid
exact configurations, `143,751` with `S(q_0) > 0` at nearest rounding `q_0`, and `15,657` single-move local minima over
all `52` moves in `box_1`. Among those minima, `13,362` (`85.3 %`) have no joint `S = 0` state in `box_1`, `2,279` are
plateaus with a joint `S = 0` state, and **`16` (`16 / 16` verified by `hz3_verify.py`) are strict traps** (`S(q_0) =
1`, every single move `>= 2`, joint move `S = 0` and crossing-free). **H-Z3 confirmed.**

### 3.5 E2: real survey chunks and Thingi10K stuck groups (`p1probe/e2/`)

```
BOOLCMP_P1_DUMP=<dumps> dotnet BooleanComparison.dll profile --ops <op> --repeat 1 --exact \
  [--safe-rounding --rounding-max-pair-tests 2000000000] [--ab sign-potential] <case>
python3 e2.py <dumps> <cases> --k 1,2,4 --node-limit 50000 --workers 4
python3 lemma1_count.py <dumps> <cases>
```

Slab pairs are rebuilt from `demos/LigniteDesktop/SurveyReconciliation.cs` (`Difference`, line 207: rounded
`plan - mined` paired with the `6 m` band slab at `z = 96` and `z = 36`).

- **Canaries 1 & 2.** Hashes with `BOOLCMP_P1_DUMP` on vs off match on every run (`42327`
  `230301658FD53D77/43683CBA47929821`, `107554` `0C8AB6BE1A6A025E/ACC97460E7FDEC5A`, `1087141`
  `65E406CCD205D963/8AA9368DDBAAA430`, `118_230` `9BE7DA3DC2C91341/6E161790AE387E44`, `slab_114_232` int
  `792A6EB6DC0BEEA9/5994BCA2F7FF5381`, `slab_252_61` int `56A6E8E37341FFA0/2E202E21C0CF03F6`). `42327` difference has
  `24,135` initial intersections, and own exact defect counts equal `lib_remaining_*` on every converged run.
- **P-L2 reproduction.** `difference` counts (`degenerate/intersecting`, comment `7823619327`) match: `slab_114_232`
  (`284` tris) `0/0` flag off and `0/0` at `K = 0` (`BOOLCMP_SIGN_SLACK=0`); `118_230` (`mined - plan`, `1,258` tris)
  `0/4` and `7/0`; `slab_252_61` (`2,264` tris) `0/0` and `5/0`. In the demo, the band step is `Intersection` (`232` and
  `3,216` tris), leaving `0/2` on both slabs with flag off (both included below). `1087141` difference has `0` initial
  intersections (`not_clean_reason = 'not closed'`).

**E2a (zero share of `S`, H: `>= 50 %` — killed).** Exact zeros are `7.6 %–22.9 %` of *all* `S` terms (`< 50 %` on
every run). Among *flipped* `S` terms (`raw -> safe` flag off): `118_230` `69.2 % -> 72.2 %` (`44,538 / 61,684` final),
`107554` final `97.3 %` (`1,621,192 / 1,666,625`), `slab_114_232` `33.7 % -> 44.2 %` (int `33.4 % -> 43.3 %`), `42327`
`31.4 % -> 38.0 %` (`368,230 / 968,599`; stuck subset `29.0 %`, `25,554 / 88,238`), `slab_252_61` `6.5 % -> 6.9 %` (int
`8.2 % -> 8.4 %`). Zeros dominate flips only where operands share exact input planes; after a rounded cut or rotation,
harmless near-coplanar non-zero flips dominate (`10^2–10^6x` more flips than crossings).

**E2b (degenerates left by `K = 0` — confirmed).** `118_230` `K = 0` leaves `7 / 7` `exact_sliver` (`143` raw slivers,
contracted to `0` with flag off); `slab_252_61` `K = 0` leaves `5 / 5` `exact_sliver` (`63` raw, `0` flag off). Also
`100 %` exact: `42327` flag off `14 / 14` (`12` `exact_sliver`, `2` `exact_collinear`; `K = 0` cap-stopped `113 / 113`)
and `107554` flag off `12 / 12` (`11` `exact_sliver`, `1` `exact_collinear`) — **`151 / 151` exact, `0` rounding-made**.

**E2c (`NZ_k`, `NC_k` per stuck group) and Lemma 1 count.** `lemma1_count.py` finds rank-3 fixed-corner pinning inside
one pair on `1 / 11` raw groups of `118_230` and `0` post-repair groups (`4 / 64` of `42327` have rank `1`) due to seam
subdivision. In `E2c`, `pinned_by_fixed = 0` on every group.

| Run (`safe`) | Groups (`> 24` mov) | `NZ_4` feas | `NZ_4` inf (`unary` / `search`) | `NZ_4` und | `NC_1` feas / inf / und | `NC_4` feas / inf (`sliver` + `cross`) / und |
|---|---|---|---|---|---|---|
| `118_230` diff, flag off | `1` (`0`) | `0` | `1` (`1` / `0`) | `0` | `0` / `1` / `0` | `0` / `1` (`1 + 0`) / `0` |
| `slab_114_232` int, flag off | `1` (`0`) | `0` | `1` (`1` / `0`) | `0` | `0` / `1` / `0` | `0` / `1` (`1 + 0`) / `0` |
| `slab_252_61` int, flag off | `1` (`0`) | `0` | `1` (`1` / `0`) | `0` | `0` / `1` / `0` | `0` / `1` (`1 + 0`) / `0` |
| `107554` diff, flag off | `6` (`0`) | `3`* | `2` (`2` / `0`) | `1` | `0` / `6` / `0` | `0` / `6` (`6 + 0`) / `0` |
| `42327` diff, flag off | `64` (`3`) | `1`* | `60` (`59` / `1`†) | `0`† | `26` / `24` / `11` | `27`‡ / `18` (`13 + 5`) / `16` |
| `118_230` diff, `K = 0` | `2` (`0`) | `0` | `1` (`1` / `0`) | `1` | `0` / `2` / `0` | `0` / `2` (unary) / `0` |
| `slab_252_61` diff, `K = 0` | `3` (`0`) | `1`* | `2` (`2` / `0`) | `0` | `0` / `3` / `0` | `0` / `3` (`3 + 0`) / `0` |

*\*Every `NZ_4`-feasible group is proved `NC_4`-infeasible by `sliver_bound` (exact Taylor-interval upper bound on
triangle area over `box_4`), so `0 / 69` satisfy both `NZ_4` and `NC_4`. †`NZ_4` search decided at `2,000,000` nodes.
‡`19` found directly at `k = 4` (`50,000`-node cap) plus `8` inherited from `NC_1`/`NC_2` witnesses (`box_1 subset
box_2 subset box_4`); `42327` `NC_1` infeasibility is `13` `sliver_bound` + `7` `crossing_bound` + `4` `search`.*

**H-P1 confirmed:** `NZ_4` holds in `4 / 69` flag-off decidable groups (`5.8 % < 20 %`), while `26 / 61` groups of
`42327` are `NC_1`-feasible (`27 / 61` at `k <= 2`) and all `27` fail `NZ_4`.

## 4. Prior art (full texts read; papers only)

| Work | Setting | Guarantee | Price paid |
|---|---|---|---|
| Hobby, *Practical segment intersection with finite precision output* (CGTA 1999; 1993 report) | 2D segments, grid | Segments bent through crossed tolerance squares; crossings stay intersected (Thm 4.1, Lemma 4.3) | Overlaps/collapses allowed; vertex-only rounding fails (Fig. 1) |
| Guibas, Marimont, *Rounding arrangements dynamically* (IJCGA 1998) | 2D hot pixels | Continuous deformation; no node crosses a fragment (Thm 1, Cor. 1) | Fragments collapse onto each other |
| Halperin, Packer, *Iterated snap rounding* (CGTA 2002) | 2D segments | Half-pixel vertex-edge separation (Lemma 3.3, Cor. 3.2) | Drift grows with iteration depth (Lemma 3.4); collapses |
| Fortune, *Vertex-rounding a three-dimensional polyhedral subdivision* (DCG 1999) | 3D subdivisions | Crossing-free vertex rounding on grid `2^-(2 + ceil(log2 n))`, `O(n^4)` size | Finer grid; on input grid motion reaches `~6n` (Fig. 2) |
| Goodrich, Guibas, Hershberger, Tanenbaum (SoCG 1997) | 2D, 3D sketch | Output-sensitive 2D snap rounding | 3D sketch has no topology theorem |
| Devillers, Lazard, Lenhart, *3D snap rounding* (SoCG 2018; DCG 2020) | 3D triangles, grid | Continuous motion `<= 3/2` cells, equal points stay equal, no new crossings (Thm 1) | Collapses allowed; `O(n^13)` size / `O(n^15)` time; non-manifold |
| Valque, Lazard (SGP 2025) | 3D meshes to double | Heuristic fixes `527 / 4,524` Thingi10K naive-rounding self-intersections | No guarantee; thesis certified mode `~64 %` of `520` hard models |
| Diazzi et al. (arXiv:2309.09805) | rational tet meshes | `93.22 %` valid on float rounding, `99.77 %` after flips/swaps | Schönhardt polyhedron in one float cube has no representable Steiner point |

Not obtained (cited via the papers above): Greene–Yao (FOCS 1986) and Hershberger (CGTA 2013). Every positive theorem
pays with collapses, a finer grid, or non-local motion; see also
[SNAP_ROUNDING_3D_GUARANTEE_2026-11.md](SNAP_ROUNDING_3D_GUARANTEE_2026-11.md) and
[SNAP_ROUNDING_EMPTY_BALL_GUARANTEE_2026-11.md](SNAP_ROUNDING_EMPTY_BALL_GUARANTEE_2026-11.md).

## 5. What this means for the library

- **P-L2 cause.** `NZ` is the wrong invariant: `S` is dominated by harmless flips (E2a), vetoes exact-sliver
  contractions (`12 / 12`, E2b), and forbids the non-zero environment flips required by all `27` `NC`-feasible groups
  on `42327`. Without the veto, greedy single/pair moves from drifted positions miss `26` existing `box_1` `NC`
  solutions on `42327` (`3–8` movable vertices) — a joint `NC` labelling problem
  ([CLUSTER_ROUNDING_AS_LABELING_2026-12.md](CLUSTER_ROUNDING_AS_LABELING_2026-12.md)).
- **P-L1 (`Br`-aware initial rounding).** Cannot guarantee sign preservation (C2, Lemma 1) and cannot remove exact
  slivers (`sliver_bound`, E2b). As a heuristic it is dominated by solving `NC` jointly on `box_1`/`box_2` for small
  stuck clusters directly from their exact points.
- **Smallest well-defined change.** No ulp-local vertex move or `1`-step Steiner split suffices (C2, H-Z2). Bounded-drift
  crossing-free output needs **explicit edge contraction of exact slivers** (topology change, matching hot-pixel
  collapse) plus **joint `NC` search over `box_1`/`box_2` on small stuck groups** (`<= 8` movable vertices).

## 6. Open points

| Point | State |
|---|---|
| Box bound `k <= 4` ulps | accepted; `sandwich_scaled` shows escape grows with wall extent |
| Environment fixed at post-repair doubles (local test; joint group + 1-ring environment move could free more groups) | **open** (weakest point of the empirical infeasibility count) |
| `NZ` stricter than `NC` | addressed (`NC_k` measured; `27 / 61` `NC`-feasible vs `0 / 61` `NZ+NC` on `42327`) |
| Small `n` (`3` survey chunks, `2` stuck Thingi models) | accepted; establishes causes and counterexamples, not corpus rates |
| Degenerate area threshold (`1e-12 * D^2`) vs exact collinearity | addressed (`E2b`: `151 / 151` exact, `0` rounding-made) |
| Pre-registered fixed-wall pinning mechanism absent post-repair | addressed (`pinned_by_fixed = 0`; failures are environment coupling + `sliver_bound`) |
| `16 / 61` `42327` groups `NC_4`-undecided at `50,000` nodes (`3` `> 24` movable) | accepted; bounds `42327` `NC_4` feasibility to `[27/61, 43/61]` while `NZ_4+NC_4` is `0/61` |
| H-Z3 strict traps from toy `[-3, 3]^3` sampling (`z3_f2.py` timed out) | accepted; existence proof, complemented by `26` real `NC_1` groups on `42327` |
| Greene–Yao (1986) and Hershberger (2013) not read in full | open |
| Semantics-preserving sliver-contraction rule on thin solids | open; outside P1 scope |
