# Exact-predicate continuous collision detection (`ExactContinuousCollision`)

Status: design and implementation (PR 1, Tier L). Builds directly on the conservative Tight Inclusion solver in [`CCD.md`](CCD.md) (`ContinuousCollision`, `MeshSweepCollision`).

## 0. Summary

- **Goal:** Eliminate all false positives from linear-trajectory continuous collision detection (CCD) at `MinSeparation == 0`, and compute the exact algebraic first time of contact `t*` in `[0, 1]`.
- **Two-stage architecture:** Stage 1 runs the existing conservative `CcdSolver` (Wang et al. 2021 Tight Inclusion; zero false negatives, fast double filter). Stage 2 runs an exact integer Sturm/GCD algebraic solver only on surviving `Collision` or `IterationLimit` pairs.
- **Scope boundary (fundamental limit):** Exact certification covers `MinSeparation == 0` with linear vertex trajectories (degree <= 3 coplanarity polynomial, degree <= 2 barycentric numerators). Queries with `MinSeparation > 0` remain on conservative `ContinuousCollision`, because minimum Euclidean separation leads to piecewise degree 4-6 equations.
- **Exact ToI type:** `ExactCcdTime` stores either a canonical rational `Num/Den` or a primitive square-free integer polynomial `S(t)` of degree 2 or 3 with an isolating dyadic interval refined to adjacent IEEE-754 doubles (`TimeLo <= t* <= TimeHi`, 1 ulp) plus exact `ToDoubleNearest()`.
- **Mesh sweep integration:** `MeshSweepCollision.ExactCertification = false` (opt-in, default off so existing callers remain bit-identical). When enabled, chunked `AbandonAfter` uses the exact upper bracket `TimeHi`, keeping parallel and serial runs deterministic and sound.

## 1. Prior art

- **Wang et al. 2021** (*A Large-scale Benchmark and an Inclusion-based Algorithm for Continuous Collision Detection*, ACM TOG 40(5), art. 188, MIT): conservative inclusion root finder already built in `intersection/ContinuousCollision.cs`. Uses symbolic solving only offline for ground truth.
- **Belgrod et al. 2021/2023** (*Time of Impact Dataset for Continuous Collision Detection and a Scalable Conservative Algorithm*, arXiv:2112.06300, Apache-2.0): establishes the two-stage exact ground-truth workflow: filter with Tight Inclusion first, then validate surviving candidates with an exact solver.
- **Brochu et al. 2012; Wang et al. 2022** (*Fast and Exact Root Parity for Continuous Collision Detection*, CGF 41(2)): exact crossing parity predicates cannot distinguish 0 from 2 roots (double crossings in one step) and do not directly return the earliest ToI.
- **Tang et al. 2014 (BSC); Wang et al. 2015 (TightCCD):** Bernstein sign classification / cubic solvers; Wang et al. 2021 demonstrated false negatives on degenerate benchmark queries.
- **Exact univariate real algebra (Basu, Pollack, Roy):** square-free reduction, Sturm sequences, GCD exact-zero tests, and Bernstein hull refinement isolate and compare real algebraic roots over `Z[t]` without external CAS dependencies.

## 2. Mathematical derivation

### 2.1 Per-axis exact integer normalization

Given 24 finite `double` coordinates (four points at `t = 0` and four at `t = 1`), each axis `c` is decomposed using `ExactPoint3.Decompose` into `m * 2^e`. Let `e_c` be the minimum exponent among non-zero values on axis `c`. Shifting every mantissa left by `e - e_c` yields exact `BigInteger` linear trajectories `X_i(t) = P_i + t * D_i` with `P_i = s_i` and `D_i = e_i - s_i`.

Because the map `(x, y, z) -> (2^-e_0 x, 2^-e_1 y, 2^-e_2 z)` is a positive diagonal affine scaling, every coplanarity sign, collinearity sign, barycentric coordinate `(u, v)`, and contact time `t*` is preserved exactly. Under any uniform `2^k` scale, all exponents shift by `+k`, so `e - e_c` and the resulting `BigInteger` polynomials are bit-identical.

### 2.2 Unified bilinear formulation

Write the contact equation as `u * w1(t) + v * w2(t) = r(t)` with:

- **Vertex-triangle `(p, a, b, c)`:** `r = p - a`, `w1 = b - a`, `w2 = c - a`, domain `Omega_VF = {u >= 0, v >= 0, u + v <= 1}`.
- **Edge-edge `(a, b, c, d)`:** `r = c - a`, `w1 = b - a`, `w2 = c - d`, domain `Omega_EE = [0, 1]^2`.

Define `n(t) = w1(t) x w2(t)` (degree <= 2) and the coplanarity polynomial `P(t) = r(t) . n(t) = det(r(t), w1(t), w2(t))` (degree <= 3). On any axis `k` where `n_k(t*) != 0`, Cramer's rule gives `u * n_k = U_k` and `v * n_k = V_k` where `U_k = (r x w2)_k` and `V_k = (w1 x r)_k` (degree <= 2). Multiplying the domain inequalities by `|n_k(t*)| > 0` reduces containment to exact signs of `U_k`, `V_k`, and `n_k - U_k - V_k` (VF) or `n_k - U_k`, `n_k - V_k` (EE).

### 2.3 Sturm sequence with positive-multiplier pseudo-remainder

Standard pseudo-remainder division multiplies by `b_m^(deg a - deg b + 1)`, which flips signs when `b_m < 0` and the degree difference is odd. `IntPoly.PseudoRemPos` instead multiplies each elimination step by `|b_m| / gcd(|a_k|, |b_m|) > 0`. Every multiplier is strictly positive, so `p_{i+1} = -PrimitivePos(PseudoRemPos(p_{i-1}, p_i))` preserves the exact Sturm sign property for every leading coefficient sign and keeps coefficients small.

Roots of a primitive square-free polynomial `S(t)` in `(0, 1)` are isolated by first stripping factors `t` and `t - 1`, handling linear polynomials directly, resolving quadratic polynomials to exact rationals whenever the discriminant is a perfect square, and otherwise bisecting `(0, 1)` using Sturm sign variations. If a dyadic midpoint ever hits `S(m) == 0`, the linear factor `(2^s t - m)` is divided out immediately, the exact rational root `m` is emitted, and isolation continues on the quotient. Every algebraic isolating interval `(a, b)` therefore strictly satisfies `S(a) * S(b) < 0`.

### 2.4 Exact sign at an algebraic root (`SignAtRoot`)

Let `t*` be the unique root of a primitive square-free `S(t)` inside an open dyadic interval `(a, b)` with `S(a) * S(b) < 0`. For any polynomial `g(t)` in `Z[t]`:

1. Compute `h = gcd(S, g)`. Because `h | S` and `S` is square-free with a unique root in `(a, b)`, `g(t*) == 0` if and only if `deg(h) >= 1` and `h(a) * h(b) < 0`. (Neither `h(a)` nor `h(b)` can be zero since `S(a) != 0` and `S(b) != 0`.)
2. Otherwise `g(t*) != 0` is guaranteed. Refine `(a, b)` by dyadic bisection using `S` until the exact `BigInteger` Bernstein control coefficients of `g` on `[a, b]` are all strictly positive (`+1`) or all strictly negative (`-1`). This always terminates because `|g(t*)| > 0`.

### 2.5 Degenerate and identically coplanar cases

- **Static `t = 0` check:** Tested first in `BigInteger`. If already touching at `t = 0`, return exact rational `0`.
- **Case 1 (`P(t) != 0`):** Isolate all distinct real roots of `squarefree(P)` in `(0, 1)` in ascending order (stopping past `timeLimit`), and test `t = 1` if `timeLimit == 1` and `P(1) == 0`. At each candidate `t*`:
  - If some `n_k(t*) != 0`, run the exact Cramer sign test above.
  - If `n(t*) == 0` (parallel edges, collinear triangle, or collapsed primitive): if `w1 = w2 = 0`, require `r = 0`; else pick a non-zero edge vector `e in {w1, w2}` and an axis `m` with `e_m != 0`, verify exact collinearity `r x e = 0`, and check exact 1D interval overlap (`r_m` in `[min(0, w1_m, w2_m), max(0, w1_m, w2_m)]` for VF; `[0, w1_m]` overlapping `[r_m, r_m - w2_m]` for EE).
- **Case 2 (`P(t) === 0`, identically coplanar):** Since `t = 0` is disjoint, the earliest contact `t*` in `(0, 1]` must be a root of at least one boundary or degeneracy polynomial (completeness proof: if `n(t*) != 0` and all inequalities were strictly positive, continuity would contradict `t*` being the first contact; if `n(t*) == 0` and `n != 0`, `t*` is a root of all non-zero `n_k`; if `n === 0` identically, either `r x e = 0` enters at a root of `r x e`, or collinear endpoints cross at a root of a pairwise linear coordinate difference). We collect all distinct roots in `(0, 1)` of:
  1. all non-zero components of `n`;
  2. for each non-zero `n_k`, all non-zero boundary numerators (`U_k`, `V_k`, `n_k - U_k - V_k` for VF; `U_k`, `n_k - U_k`, `V_k`, `n_k - V_k` for EE);
  3. all non-zero components of `r x w1` and `r x w2`;
  4. when `n === 0`, all non-zero pairwise linear differences (`r_c`, `r_c - w1_c`, `r_c - w2_c` for VF; `r_c`, `r_c - w2_c`, `r_c - w1_c`, `r_c - w1_c - w2_c` for EE).
  Candidates are sorted with `ExactCcdTime.CompareTo`, deduplicated, and tested with `ContainsAtTime` in ascending order (plus `t = 1` if `timeLimit == 1`).

### 2.6 Exact `ExactCcdTime` bracketing and total order

- **Subnormal-safe 1-ulp bracket:** For an algebraic root in `(a, b)`, if `a == 0` and `b/2^sh > 2^-1075`, probe `2^-1075` and binary-search the exponent `e in [-1075, eHi]` (strictly shrinking `(a, b, sh)` and never probing outside it, so sibling roots below `2^-1075` stay isolated). The stored `TimeLo <= t* <= TimeHi` satisfy `TimeHi <= ExactInterval.Up(TimeLo)`, and testing the exact dyadic midpoint `(TimeLo + TimeHi) / 2` gives the exact correctly-rounded `ToDoubleNearest()`.
- **Exact `CompareTo`:** Handles `NoContact` (`+infinity`), fast disjoint double-bracket checks, rational-rational cross-multiplication, rational-algebraic evaluation, and algebraic-algebraic comparison. When two algebraic brackets overlap on `(lo, hi)`, compute `G = gcd(S1, S2)`. Because `S1, S2` are non-zero at all four endpoints, `t1* == t2*` if and only if `deg(G) >= 1` and `G(lo) * G(hi) < 0`. Otherwise bisect until the intervals are disjoint.
- **Public `double` convention:** `ExactCcdResult.TimeOfImpact` equals `TimeLo` on `Collision` (preserving the conservative invariant "no contact on `[0, TimeOfImpact)`"), while `ExactCcdTime.ToDoubleNearest()` returns the closest IEEE-754 double.

### 2.7 `MeshSweepCollision.ExactCertification`

When `ExactCertification == true` (requires `Options.MinSeparation == 0`, else `InvalidInput`):

- Stage 1 runs `CcdSolver` as usual (respecting chunked `AbandonAfter`). Only `Collision` or `IterationLimit` results invoke Stage 2 (`ExactContinuousCollision.SolveExactStage`).
- If Stage 2 proves `NoCollision`, the pair is converted to `CcdStatus.NoCollision`.
- If Stage 2 proves `Collision`, the pair reports `CcdStatus.Collision`, `TimeOfImpact = exact.TimeLo`, `NearContactTime = exact.TimeHi`, `ToleranceReached = exact.TimeHi - exact.TimeLo`, `ErrorBound = 0`, and stores `ExactTime = exact.Time`.
- Because `NearContactTime = exact.TimeHi >= t*`, the existing chunked `bound = Math.Min(bound, res[k].NearContactTime)` update remains sound and schedule-independent (parallel == serial).
- Surfaces that cross at `t = 0` ([CCD.md](CCD.md) 10.14) give `ExactEarliestTimeOfImpact = 0` with `EdgeTriangle` contacts: the first contact of a vertex and a triangle, or of two edges, does not see them.
- The final serial reduction takes the exact minimum using `ExactCcdTime.CompareTo`, sets `EarliestTimeOfImpact = min.TimeLo`, `EarliestNearContactTime = min.TimeHi`, and keeps exact simultaneous ties when `CollectAll == false`.

- **MeshSweepCollision notes:** `ExactCcdTime` is stored inline on `SweepContact` (no extra heap indirection on exact sweeps; enlarges `SweepContact` even when `ExactCertification` is false, accepted as negligible for typical contact lists).
- **Termination & stack safety (Class 14):** Sturm root isolation uses an explicit `Stack<IsolateFrame>` (`IntPoly.IsolateIterative`) so deeply separated roots within `CcdSolver.InputRange` never overflow the call stack. Stage 2 has no artificial iteration cap (keeping exactness unconditional); for primitive square-free integer polynomials of degree <= 3, the Mahler bound guarantees finite root separation and exact termination of isolation, `SignAtRoot`, and `CompareTo` (worst-case coefficient height grows linearly with bit separation). In `benchmarks/CcdBenchmark` (`exact`), the adversarial `~2^-1747.5` close-root case (`deep_close_roots`) completes in `3.316 ms` (median of 3 rounds, returning `Collision` with bracket `[0, 5E-324]`), and on the real-data ToI sample `n-body-simulation/18ee` (41,036 edge-edge queries against `mma_bool`, independent review) conservative `ContinuousCollision` had 1 false positive (`q7669`) while `ExactContinuousCollision` had 0 FP / 0 FN with a `177 ms` slowest query (~1 in 41k at roughly 4-9x cost, worth it only where a single false positive matters).

## 3. Guarantees

- **G1 (exactness, zero false negatives and zero false positives):** For `MinSeparation == 0` and finite linear trajectories, `Collision` iff there exists `(t, u, v)` in `[0, timeLimit] x Omega` with exact real `F(t, u, v) = 0`.
- **G2 (exact earliest time):** `ExactCcdTime` represents the exact minimum such `t*`, with `TimeLo <= t* <= TimeHi` within 1 ulp and exact tie detection via `CompareTo`.
- **G3 (determinism & scale invariance):** No `float`, no FMA, no parallel loops in `ExactContinuousCollision.cs` (enforced by `.editorconfig`). Uniform `2^k` scales are bit-identical. `MeshSweepCollision` parallel equals serial.

## 4. Test plan and hand-applied mutants

Tests live in `tests/geometry3Sharp.Tests/ExactContinuousCollisionTests.cs`:

- Constructed exact VF/EE contacts (interior, edge, hypotenuse, vertex, `t = 0`, `t = 1`, zero motion, collapsed/degenerate).
- Grazing misses (`1e-15`, 1-ulp at UTM offset) where conservative `ContinuousCollision` returns false `Collision` while `ExactContinuousCollision` returns `NoCollision`.
- Double-crossing root-parity counterexample (even root parity yet exact hit at earliest root `t1`).
- Tangential multiplicity-2 grazing root.
- Irreducible cubic irrational roots (1-ulp bracket, `ToDoubleNearest()`, distinguishing roots `< 1e-20` apart, exact tie between distinct geometry pairs sharing the same cubic root), reducible cubic midpoint rational hit, and deeply separated close roots (`~2^-1747.5`, iterative stack).
- Subnormal contact times (`~2^-1070`, `2^-1075` midpoint tie, `(2^-1075, 2^-1074)`, `(2^-1074, 2^-1073)`, `< 2^-1075`, straddling `2^-1022`) and extreme coordinates (`> 2^1000`, mixed `2^-300` / `2^300`, within-axis `2^-1074` to `2^1020`).
- Case 1 zero-normal contact, Case 2 (`P(t) === 0`): coplanar sliding, translating coplanar edges, genuinely rotating coplanar edges (`n(t*) == 0`), always-collinear 1D segments, collapsing triangle.
- `TimeLimit` strict boundaries (including `-0.0`), Stage 1 vs Stage 2 randomized differential oracle with independent raw-coordinate witness and earliest-root checks, `Similarity.All()` invariance (rational `t = 1/3` and irrational `t^3 - 3t + 1` cubic), `FromDouble` boundaries/errors, and `MeshSweepCollision.ExactCertification` (rejection of `MinSeparation > 0`, grazing-miss sweep, multi-contact exact minimum with `CollectAll = true`/`false` and default `BlockSize` / `BlockSize = 1`, exact simultaneous ties, `TimeLimit < 1`, self-sweep, `IterationLimit` miss, reuse, determinism).

### Hand-applied mutants (verified 2026-12-20)

| # | Mutant | Result | Killing test |
|---|---|---|---|
| M1 | Drop `t = 0` check | Killed | `Case2_CoplanarAndCollinear_Exact`, `VertexTriangle_ConstructedContacts_Exact`, `EdgeEdge_ConstructedContacts_Exact` |
| M2 | Drop `t = 1` check | Killed | `Case2_CoplanarAndCollinear_Exact`, `VertexTriangle_ConstructedContacts_Exact`, `EdgeEdge_ConstructedContacts_Exact` |
| M3 | Skip Case 2 (`P(t) === 0`) | Killed | `Case2_CoplanarAndCollinear_Exact` |
| M4 | Drop degenerate `n(t*) == 0` branch | Killed | `Case2_CoplanarAndCollinear_Exact` |
| M5 | Drop GCD exact-zero check in `SignAtRoot` | Killed | Timeout (120 s; infinite refinement loop without GCD zero test) |
| M6 | Flip Sturm remainder sign (`+` instead of `-`) | Killed | `Cubic_ThreeRealRootsInOpenUnitInterval_SturmIsolation`, `Subnormal_SiblingRootsBelowHalfEpsilon` |
| M7 | Use `TimeLo` instead of `TimeHi` for `NearContactTime` / `AbandonAfter` | Killed | Equivalent for contact selection/status (no IEEE-754 double lies strictly between `TimeLo` and `TimeHi`); killed on public `Result.NearContactTime == TimeHi` assertion in `MeshSweep_ExactCertification_ExactTiesReuseDeterminismAndInvariance` |
| M8 | Drop `MinSeparation != 0` guard in `MeshSweepCollision.Compute()` | Killed | `MeshSweep_ExactCertification_RejectsMinSeparation` |
| M9 | Change `t.CompareTo(limitTime) > 0` to `>= 0` | Killed | `TimeLimit_AndInvalidInput` (added exact `t = 0.5` at `timeLimit = 0.5` after initial survivor) |
| J | Replace `if (exactTime.CompareTo(o.MinExactTime) < 0)` with unconditional assignment in `MeshSweepCollision.record()` | Killed | `MeshSweep_ExactCertification_MultiContactMinimum_CollectAllAndEarliestOnly` |
| RB | Replace `if (exactCert && o.MinExactTime.CompareTo(ExactEarliestTimeOfImpact) < 0)` with `if (exactCert && o.MinExactTime.HasValue)` in `MeshSweepCollision.Compute()` cross-job reduction | Killed | `MeshSweep_ExactCertification_MultiContactMinimum_CollectAllAndEarliestOnly` (`BlockSize = 1`) |
| N2 | EE branch B: drop `sBD > 0` from `seg1` strictly below `seg2` | Killed | `CollinearEdgeEdge_PartialOverlap_KillsN2` |
| N13 | Case 1: test `t = 1` even when `timeLimit < 1` | Killed | `AboveInputRange_ContactOnlyAtOne_TimeLimitHalf_KillsN13` |
| N15 | `FromRational`: set `TimeLo = near` when rounding up (`near > q`) | Killed | `RationalBracket_RoundsUp_KillsN15` |
| N21 | VF branch B: `geSome && leSome` to `geSome` | Killed | `CollapsedTriangle_CollinearPointBeyond_KillsN21` |
| N26 | `CompareRationalToAlgebraic`: flip side at inner rational | Killed | `RationalInsideAlgebraicBracket_KillsN26` |

### Equivalent / defensive mutants (independent review)

Independent review of head `8b5c562` also evaluated mutants `A`–`K`: `D`, `F`, `H`, and `K` were killed, `J` was killed by the test added above, and **`A`, `B`, `C`, `E`, `G`** were classified as equivalent (dead defensive paths guarding internal invariants in `FromAlgebraic`, `FromRational`, `ExactDiv`, `BernsteinSignOnDyadicInterval`, and `SignAtRoot`). They are retained intentionally as fail-safe defensive invariants rather than weakened or removed. Delta review of head `7c8bd85` identified `RB`, killed by the `BlockSize = 1` case added above. Independent review of head `c2e5850` (and `7c8bd85`, comment `7885565551`) also classified **`N1`** and **`N6`** as equivalent and **`N8`** as equivalent for status and times, while `N2`, `N13`, `N15`, `N21`, and `N26` are killed by the tests added above.
