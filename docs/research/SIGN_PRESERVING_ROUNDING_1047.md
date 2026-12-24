# Sign-preserving rounding of a stuck group (#1047, lane P1)

Lane P1 of [#1047](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1047), 2026-12-18. Research note only: no
library change. Pre-registration: #1047 comment `7823941114`; census, P-L2 controls and headline summary: comments
`7814385489`, `7817911042` (`NEAR_COPLANAR_ROUNDING_DESIGN.md` on PR #3001), `7823619327` and `7840157270`. Probe tools:
branch `claude/p1-sign-preserving-probe`, commit `a294e27` (draft PR
[#3058](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3058), never merged), atop P-L2 spike head
`d1b5bd2a3ef6b392cc1feae298927ec8cf00bff6` (`claude/project-thread-j5evzx-signpotential`).

**Data provenance.** Mesh inputs, `BOOLCMP_P1_DUMP` state dumps and the E1/E2 detail dumps (`.jsonl` logs behind sample
counts, timings, scaled-sandwich cell counts, canary hash pairs, flip totals and section 3.5 table counts) are local
only and are not in the repository; the probe scripts and commands below reproduce them.

**Answer in short.** No. Keeping all signs (`SP_k`) fails on three fixed planes (Lemma 1). Keeping non-zero signs (`NZ_k`)
holds in `4 / 69` `NZ_4`-decided groups (`5.8 %`, H-P1) and `0 / 69` avoid degenerates, failing on moved *environment*
vertices (`pinned_by_fixed = 0`). A scaled sandwich fails `NC_k` (`k <= 4`, escape `k = s + 1`, C2) and `1`-step Steiner
splits fail (H-Z2 **killed**). Real groups split into exact-sliver / deep-crossing groups (`NC_4` infeasible) and `26 / 61`
`42327` groups passing `NC_1` (`27 / 61` at `k <= 2`; `6 / 61` full 1-ring `NC*_1`, `16 / 26` clashing on the drifted
1-ring), all failing `NZ_4` — explaining why `S`-veto (P-L2) stalls (E2b, H-Z3).

## 1. Question and definitions

`ExactMeshBoolean` outputs exact rational vertices `v`; rounding maps each `v` to doubles `r(v)`, while input vertices
are already doubles and stay fixed. A *stuck group* is a vertex-connected component of output triangles that still
intersect or fall below the degenerate-area limit after `MeshRoundingRepair` (#1047 comment `7814385489`). Non-group
vertices stay at their post-repair doubles (section 6).

- **Relevant quadruples:** for every post-repair box-overlapping pair `(t, u)` (`near(box)` on P-L2) with `t` in the
  group and `u` in the group or its neighbourhood, every `4` distinct corners: `15` (`6` vertex-plane + `9` edge-edge)
  when disjoint, `5` (`4` vertex-plane + `1` opposite-edge) sharing `1` corner, `1` hinge sharing an edge (`2` corners).
  (P-L2's `S` sums only the vertex-plane subset, measured in E2a.) A quadruple is *movable* if it holds a non-input
  group vertex.
- **Box `k`:** each movable `v` takes `(2k + 1)^3` grid points within `k` `nextafter` steps per axis of `round(v)`.
- **`SP_k` / `NZ_k`:** an assignment in box `k` keeps every relevant `orient3d` sign (`SP_k`, zeros included), or keeps
  every *non-zero* relevant sign with no crossing on relevant pairs and no collinear group triangle (`NZ_k`).
- **`NC_k` and `NC*_k`:** `NC_k` (group-pair relaxation) requires no pair defect (intersection outside shared corners or
  shared edge) on relevant pairs and no group triangle with `area < 1e-12 * D^2` (`D` mesh box diagonal). Since
  snapping `movable` back to `box_k` also deforms non-group 1-ring triangles drifted during repair, **`NC*_k`** enforces
  the same repair validity across *all* moved triangles `star(movable)` and their dynamically swept box-overlapping mesh
  neighbours.

## 2. Claims

- **C1 (zeros).** `SP_k` fails for all `k` whenever a non-double group vertex `v` has zero relevant quadruples with three
  fixed corners spanning three independent planes (*section 3.1; real incidence, 3.5*).
- **C2 (non-local escape).** Valid exact `1`-movable-vertex configurations exist where `NZ_k` fails for all `k`, `NC_k`
  fails for `k <= 4`, and minimum escape scales linearly with wall extent (*section 3.3*).
- **C3 (real groups).** `NZ_4` holds in `< 20 %` of `NZ_4`-decided (`<= 24`-movable) stuck groups (`4 / 69 = 5.8 %`,
  H-P1), and `0 / 69` satisfy `NZ_4` and `NC_4`; on `42327` (`61` `<= 24`-movable groups), `NC_k` holds on `26 / 61` at
  `k = 1` and `27 / 61` at `k <= 2` (and `k = 4`; `+ 1` further `NC_k`-undecided group certified via `NC*_1`, `28 / 61`),
  while full 1-ring `NC*_1` holds on `>= 6 / 61`, all failing `NZ_4` (*section 3.5*).
- **C4 (single-vertex traps).** With two movable vertices, nearest rounding can be a strict local minimum of `S` under
  all single-vertex moves in `box_1` while a joint `box_1` move gives `S = 0` and zero crossings (*section 3.4*).

## 3. Argument, Z3 search and real-case tests

### 3.1 Lemma 1: three independent fixed-plane zeros force `r(v) = v`

Let `v` be the transverse crossing of input edge `a1a2` of `A` with input triangle `b = (b1, b2, b3)` of `B`, and `c, d`
opposite input corners of two non-coplanar `A` faces on `a1a2`. If output pieces keep those corners so `(b1, b2, b3, v)`,
`(a1, a2, c, v)` and `(a1, a2, d, v)` are relevant, all three have exact `orient3d = 0`. Preserving them restricts
`r(v)` to three fixed double planes meeting uniquely at `v`, forcing `r(v) = v` — impossible when `v` is not a double. ∎

When seam triangulation subdivides `b`, local pairs around `v` hold new vertices instead of `(b1, b2, b3)`
(`lemma1_count.py`, 3.5); globally across `b`'s kept sub-triangles, keeping coplanar zeros without collapsing triangles
still propagates `b`'s plane to `v` whenever three non-collinear fixed corners on `b`'s plane survive in `v`'s patch.

### 3.2 Convex single-vertex cells vs multilinear coupling

For one movable vertex `p` against *exact* fixed corners with no exact zeros, `orient3d(a, b, c, p) > 0` defines an open
convex polyhedron around `v`, and `NZ_k` fails iff it misses the discrete `(2k + 1)^3` grid of `box_k` (with exact zeros,
collinearity and boundary crossings must also be excluded). Against *post-repair* environment doubles `r(a), r(b), r(c)`,
the shifted half-spaces need not contain `v` and can have empty intersection in `R^3` (the unary failures of 3.5). With
`>= 2` movable vertices, `orient3d` is multilinear and non-convex, so single-vertex moves can stall.

### 3.3 E1: small configurations (`benchmarks/BooleanComparison/p1probe/e1/`)

Grid `Z^3` scaled by `N = 16`, fixed corners in `[-3, 3]^3`, rational movable vertices inside unit cells; Z3 bit-vector
models are re-checked in independent exact integer code (`exact_check.py`, `analyse_f1.py`).

| Family & command (on `a294e27`) | Query | Result |
|---|---|---|
| F1 (`python3 z3_f1.py`): 1 movable, 2 walls | valid exact, `NZ_k = 0` | SAT `k = 1` (`68 s`), `k = 2` (`279 s`); non-parallel `k = 1` (`107 s`). `analyse_f1.py`: `NZ_1,2,4 = 0`; `NC` `20/95/567` and `17/76/433` of `27/125/729` |
| Sandwich (`python3 sandwich.py`): `P = (1/4)^3`, `z = 0, 1` | procedural canary | `NZ_k = 0` for all `k` (`pinned_by_fixed = 1`); `NC_1 = 0`, `NC_2 = 8` |
| Scaled sandwich (`python3 sandwich_scaled.py`), `s in {1,2,4,8}` | `NC_k` (`k = 1/2/4`) | `s = 1`: `0/8/56`; `s = 2`: `0/0/24`; `s = 4`: `0/0/0`; `s = 8`: `0/0/0` (`NZ = 0` throughout) |

Over the `xy` wall-overlap rhombus `|x| + 2|y| <= 3s` (containing `[-s, s]^2`), every integer `z` touches `z in {0, 1}`
or crosses a wall, so escaping without crossings needs `k >= s + 1 = Theta(s)` (**H-Z1 confirmed** at `s >= 4`, C2).

**H-Z2 killed (canary 3 Steiner prediction falsified).** Splitting each pinning wall at the projection of `round(P)` and
stepping one grid unit away (`steiner_fix`) fails on the sandwich (`fixed: False`) and F1 model 2 (inapplicable on model
1): a `1`-step lift over span `3` leaves tilted sub-planes still excluding `box_1` or piercing edges. Canary 3's other
two checks passed (`python3 canary.py`: sandwich `NZ_k = 0`; two points in one free cell `NZ_1` feasible).

### 3.4 E1: single-vertex traps (`z3_f2.py`, `hz3_random.py`, `hz3_verify.py`)

Family F2 (`T1 = (P1, A0, A1)`, `T2 = (P2, A2, A3)`, wall `W`, `k = 1`). `z3_f2.py` timed out at `3,000 s`; exact random
sampling (`python3 hz3_random.py <seed> 200000`, seeds `11–13`, `600,000` draws) gave `148,825` valid configs, `143,751`
with `S(q_0) > 0`, and `15,657` single-move local minima over all `52` moves in `box_1`: `13,362` (`85.3 %`) have no
joint `S = 0` state, `2,279` are plateaus with joint `S = 0`, and **`16` (`16 / 16` verified by `hz3_verify.py`) are
strict traps** (`15` at `S(q_0) = 1 -> >= 2`, `1` at `S(q_0) = 2 -> >= 3`; joint `S = 0`, crossing-free). **H-Z3
confirmed.**

### 3.5 E2: real survey chunks and Thingi10K stuck groups (`p1probe/e2/`)

```
BOOLCMP_P1_DUMP=<dumps> dotnet BooleanComparison.dll profile --ops <op> --repeat 1 --exact \
  [--safe-rounding --rounding-max-pair-tests 2000000000] [--ab sign-potential] <case>
python3 e2.py <dumps> <cases> --k 1,2,4 --node-limit 50000 --workers 4 && python3 lemma1_count.py <dumps> <cases>
```

Slab pairs follow `demos/LigniteDesktop/SurveyReconciliation.cs` (`Difference`, line 207: rounded `plan - mined` paired
with the `6 m` band slab at `z = 96` and `z = 36`).

- **Canaries 1 & 2.** Hashes with `BOOLCMP_P1_DUMP` on vs off match on every run (`42327`
  `230301658FD53D77/43683CBA47929821`, `107554` `0C8AB6BE1A6A025E/ACC97460E7FDEC5A`, `1087141`
  `65E406CCD205D963/8AA9368DDBAAA430`, `118_230` `9BE7DA3DC2C91341/6E161790AE387E44`, `slab_114_232` int
  `792A6EB6DC0BEEA9/5994BCA2F7FF5381`, `slab_252_61` int `56A6E8E37341FFA0/2E202E21C0CF03F6`). `42327` difference has
  `24,135` initial intersections; own exact defect counts equal `lib_remaining_*` on every converged run.
- **P-L2 reproduction.** `difference` counts (`degenerate/intersecting`, comment `7823619327`) match: `slab_114_232`
  (`284` tris) `0/0` flag off, `0/0` at `K = 0` (`BOOLCMP_SIGN_SLACK=0`); `118_230` (`mined - plan`, `1,258` tris) `0/4`
  and `7/0`; `slab_252_61` (`2,264` tris) `0/0` and `5/0`. The demo's band step is `Intersection` (`232` and `3,216`
  tris), leaving `0/2` on both slabs with flag off (included below). `1087141` has `0` initial intersections
  (`not_clean_reason = 'not closed'`).

**E2a (zero share of `S`, H: `>= 50 %` — killed).** Exact zeros are `7.6 %–22.9 %` of *all* `S` terms (`< 50 %`
everywhere). Among *flipped* `S` terms (`raw -> safe` flag off): `118_230` `69.2 % -> 72.2 %` (`44,538 / 61,684` final),
`107554` final `97.3 %` (`1,621,192 / 1,666,625`), `slab_114_232` `33.7 % -> 44.2 %` (int `33.4 % -> 43.3 %`), `42327`
`31.4 % -> 38.0 %` (`368,230 / 968,599`; stuck `29.0 %`, `25,554 / 88,238`), `slab_252_61` `6.5 % -> 6.9 %` (int `8.2 %
-> 8.4 %`). Zeros dominate flips only on shared exact input planes; after a rounded cut or rotation, harmless
near-coplanar non-zero flips dominate (`10^2–10^6x` more flips than crossings).

**E2b (`K = 0` degenerates — confirmed).** `118_230` `K = 0` leaves `7 / 7` `exact_sliver` (`143` raw, `0` flag off);
`slab_252_61` `K = 0` leaves `5 / 5` `exact_sliver` (`63` raw, `0` flag off); `42327` leaves `14 / 14` exact (`12`
sliver, `2` collinear; `K = 0` cap-stopped `113 / 113`) and `107554` `12 / 12` (`11` sliver, `1` collinear) — **`151 /
151` exact, `0` rounding-made**.

**E2c (`NZ_k`, `NC_k`, `NC*_k`) and Lemma 1 count.** Single-pair rank-3 fixed pinning occurs on `1 / 11` raw groups of
`118_230` and `0` post-repair groups (`4 / 64` of `42327` rank `1`); `pinned_by_fixed = 0` on every group.

| Run (`safe`) | Groups (`>24` mov) | `NZ_4` feas | `NZ_4` inf (`un`/`srch`) | `NZ_4` und | `NC_1` f/i/u | `NC_4` f / i (`slv`+`crs`) / u | `NC*_1` f/i/u |
|---|---|---|---|---|---|---|---|
| `118_230` diff, off | `1` (`0`) | `0` | `1` (`1`/`0`) | `0` | `0/1/0` | `0` / `1` (`1+0`) / `0` | `0/1/0` |
| `slab_114_232` int, off | `1` (`0`) | `0` | `1` (`1`/`0`) | `0` | `0/1/0` | `0` / `1` (`1+0`) / `0` | `0/1/0` |
| `slab_252_61` int, off | `1` (`0`) | `0` | `1` (`1`/`0`) | `0` | `0/1/0` | `0` / `1` (`1+0`) / `0` | `0/1/0` |
| `107554` diff, off | `6` (`0`) | `3`* | `2` (`2`/`0`) | `1` | `0/6/0` | `0` / `6` (`6+0`) / `0` | `0/6/0` |
| `42327` diff, off | `64` (`3`) | `1`* | `60` (`59`/`1`†) | `0`† | `26/24/11` | `27`‡ / `18` (`13+5`) / `16` | `6/47`§`/8` |
| `118_230` diff, `K=0` | `2` (`0`) | `0` | `1` (`1`/`0`) | `1` | `0/2/0` | `0` / `2` (unary) / `0` | `0/2/0` |
| `slab_252_61` diff, `K=0` | `3` (`0`) | `1`* | `2` (`2`/`0`) | `0` | `0/3/0` | `0` / `3` (`3+0`) / `0` | `0/3/0` |

*\*Every `NZ_4`-feasible group is `NC_4`-infeasible by `sliver_bound` (exact Taylor-interval area bound), so `0 / 69`
pass `NZ_4 + NC_4`. †`42327` `NZ_4` search at `2M` nodes (`107554` at `200k`). ‡`27 / 61` `NC_k`-feasible at `k <= 2`
and `k = 4` (`19` direct at `k = 4` at `50k` nodes + `8` from `k <= 2`; `+ 1` `NC_k`-undecided group, `24`, certified at
`k = 1` via `NC*_1`, `28 / 61`); `NC_1` `24` inf = `13` `sliver_bound` + `7` `crossing_bound` + `4` `search`. §`NC*_1`
`47` inf = `24` `group_nc` + `23` clashing with drifted 1-ring (`18` unary, `3` sliver, `1` crossing, `1` search;
`16 / 26` `NC_1` hits); `NC*_4` is `6 / 45 / 10`. **H-P1 confirmed** (`4 / 69 = 5.8 % < 20 %`).*

## 4. Prior art (full texts read; papers only)

| Work | Setting | Guarantee | Price paid |
|---|---|---|---|
| Hobby (CGTA 1999; 1993 report) | 2D segments, grid | Bent through crossed tolerance squares; crossings kept (Thm 4.1, Lem 4.3) | Overlaps/collapses; vertex-only fails (Fig. 1) |
| Guibas, Marimont (IJCGA 1998) | 2D hot pixels | Continuous deformation; no node crosses fragment (Thm 1, Cor. 1) | Fragments collapse onto each other |
| Halperin, Packer (CGTA 2002) | 2D segments | Half-pixel vertex-edge separation (Lem 3.3, Cor. 3.2) | Drift grows with depth (Lem 3.4); collapses |
| Fortune (DCG 1999) | 3D subdivisions | Crossing-free vertex rounding on grid `2^-(2+ceil(log2 n))`, `O(n^4)` | Finer grid; input-grid motion `~6n` (Fig. 2) |
| Goodrich et al. (SoCG 1997) | 2D, 3D sketch | Output-sensitive 2D snap rounding | 3D sketch lacks topology theorem |
| Devillers, Lazard, Lenhart (SoCG 2018; DCG 2020) | 3D triangles, grid | Motion `<= 3/2` cells, equal points stay equal, no new crossings (Thm 1) | Collapses; `O(n^13)` size / `O(n^15)` time; non-manifold |
| Valque, Lazard (SGP 2025) | 3D meshes, double | Heuristic fixes `527 / 4,524` Thingi10K naive-rounding failures | No guarantee; certified mode `~64 %` of `520` hard |
| Diazzi et al. (arXiv:2309.09805) | rational tet meshes | `93.22 %` valid on float rounding, `99.77 %` after flips/swaps | Schönhardt in 1 float cube has no Steiner float |

Not obtained (cited via above): Greene–Yao (FOCS 1986), Hershberger (CGTA 2013). Every guarantee pays with collapses, a
finer grid, or non-local motion; cf. [SNAP_ROUNDING_3D_GUARANTEE_2026-11.md](SNAP_ROUNDING_3D_GUARANTEE_2026-11.md) and
[SNAP_ROUNDING_EMPTY_BALL_GUARANTEE_2026-11.md](SNAP_ROUNDING_EMPTY_BALL_GUARANTEE_2026-11.md).

## 5. What this means for the library

- **P-L2 cause.** `NZ` is the wrong invariant: `S` counts harmless flips (E2a), vetoes exact-sliver contractions (`12 /
  12`, E2b), and forbids the non-zero environment flips required by every `NC`/`NC*`-feasible group on `42327`. Without
  the veto, greedy moves leave `6` groups stuck that *still* have a clean `box_1` 1-ring state (`NC*_1`) and `16` whose
  `box_1` `NC_1` state now clashes with 1-ring neighbours drifted up to `10^11` ulps
  ([CLUSTER_ROUNDING_AS_LABELING_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CLUSTER_ROUNDING_AS_LABELING_2026-12.md)).
- **P-L1 (`Br`-aware initial rounding).** Cannot guarantee sign preservation (C2, Lemma 1) or fix exact slivers (E2b);
  dominated by joint `NC` labelling on small clusters *before* large-drift moves tear their 1-ring from `round(v)`.
- **Smallest well-defined change.** No ulp-local move or `1`-step Steiner split suffices (C2, H-Z2). Bounded-drift clean
  output needs **explicit edge contraction of exact slivers** (topology change) plus **joint `NC` labelling on small
  clusters (`<= 8` movable vertices) before large drift or over an expanded 1-ring / current-position box**.

## 6. Open points

| Point | State |
|---|---|
| Box bound `k <= 4` ulps | accepted; `sandwich_scaled` shows escape `k = s + 1` grows with wall extent |
| Non-group vertices fixed at post-repair doubles (`16 / 26` `NC_1` hits clash on drifted 1-ring; joint group + 1-ring move untested) | **open** (weakest point of the local infeasibility count) |
| `NZ` stricter than `NC` / `NC*` | addressed (`26 / 61` `NC_1`, `27 / 61` at `k <= 2`, `6 / 61` `NC*_1` feasible vs `0 / 61` `NZ+NC` on `42327`) |
| Detail dumps (`BOOLCMP_P1_DUMP` JSON, E1/E2 `.jsonl` outputs) local-only and not in repo | accepted; probe scripts and commands on `a294e27`, headline figures in #1047 comment `7840157270` |
| Small `n` (`3` survey chunks, `2` stuck Thingi models) | accepted; establishes causes and counterexamples, not corpus rates |
| Degenerate area threshold (`1e-12 * D^2`) vs exact collinearity | addressed (`E2b`: `151 / 151` exact, `0` rounding-made) |
| Fixed-wall pinning absent post-repair | addressed (`pinned_by_fixed = 0`; environment coupling + `sliver_bound`) |
| Node-cap undecided groups (`16 / 61` `NC_4`, `10 / 61` `NC*_4` at `50k`; `3` `> 24` mov; `1` `107554` `NZ_4` at `200k`) | accepted; bounds `42327` `NC*_4` to `[6/61, 16/61]` while `NZ_4+NC_4 = 0/61` |
| Toy `[-3, 3]^3` H-Z3 sampling (`z3_f2.py` timed out) | accepted; existence proof, paired with `6` real `NC*_1` groups on `42327` |
| Greene–Yao (1986) and Hershberger (2013) not read in full | open |
| Semantics-preserving sliver-contraction rule on thin solids | open; outside P1 scope |
