# M2 crossing point filter: certified double-word `Builder.Intersection` (#2220 Lever A)

Design and proof for the filtered fast path of `ConstrainedDelaunayMesh2.Builder.Intersection` (`comp_geom/ConstrainedDelaunayMesh2.cs`). The output of the mesher is unchanged bit for bit: the fast path returns a point only when its certified error interval proves that every value inside the interval rounds to the same IEEE-754 `double` as `RatioToDouble` (exact round-to-nearest, ties to even); every other pair falls back to the existing `BigInteger` path (`IntersectionExact`).

No FMA, no `float`: every operation on the fast path uses the existing certified double-word arithmetic in `math/ExactDoubleWord.cs` (`DoubleWord`, built solely from Knuth/Moller `TwoSum`, Dekker/Veltkamp `TwoProduct`, and standard IEEE-754 `double` operations; full derivation in [TRI3TRI3_DOUBLE_WORD.md](TRI3TRI3_DOUBLE_WORD.md)).

## 1. Exact quantity computed

Given four finite `double` points `a = (ax, ay)`, `b = (bx, by)`, `c = (cx, cy)`, `d = (dx, dy)` with non-parallel lines (`den != 0`), the exact rational crossing `(X*, Y*)` computed by `IntersectionExact` is:

```
abx = bx - ax,  aby = by - ay,  cdx = dx - cx,  cdy = dy - cy
acx = cx - ax,  acy = cy - ay
den = abx * cdy - aby * cdx          (exact rational, den != 0)
num = acx * cdy - acy * cdx          (exact rational)
t   = num / den                      (exact rational)
X*  = ax + t * abx = (ax * den + num * abx) / den
Y*  = ay + t * aby = (ay * den + num * aby) / den
```

`IntersectionExact` scales all eight coordinates by `2^-emin` into `BigInteger`s, ensures `den > 0`, and converts `xn / den * 2^emin` and `yn / den * 2^emin` to `double` via `RatioToDouble(num, den, scale)`:
- if exact `num == 0`: returns `+0.0` (never `-0.0`);
- if exact `|V*| >= 2^-1022` (normal range, below overflow `2^1024`): computes the exact IEEE-754 round-to-nearest, ties-to-even `double`, `RN(V*)` (53-bit significand with sticky remainder, then exact power-of-two `ScaleB`);
- below `2^-1022` (subnormal range): `ScaleB` performs a second rounding onto the subnormal grid (within 1 ulp).

## 2. Certified double-word evaluation (`TryIntersectionFast`)

```csharp
DoubleWord abx = DoubleWord.Diff(b.x, a.x);
DoubleWord aby = DoubleWord.Diff(b.y, a.y);
DoubleWord cdx = DoubleWord.Diff(d.x, c.x);
DoubleWord cdy = DoubleWord.Diff(d.y, c.y);
DoubleWord den = abx * cdy - aby * cdx;
DoubleWord acx = DoubleWord.Diff(c.x, a.x);
DoubleWord acy = DoubleWord.Diff(c.y, a.y);
DoubleWord num = acx * cdy - acy * cdx;
DoubleWord t = DoubleWord.Div(num, den);
if (!t.IsValid) return false;
DoubleWord x = DoubleWord.Of(a.x) + t * abx;
DoubleWord y = DoubleWord.Of(a.y) + t * aby;
if (x.RoundsTo(out double rx) && y.RoundsTo(out double ry)) {
    result = new Vector2d(rx, ry);
    return true;
}
return false;
```

## 3. Error-bound chain & range invariant

Each `DoubleWord` `(Hi, Lo, Err)` with `IsValid` (`Err < +inf`) satisfies:
1. **Range invariant:** `Hi == 0` or `|Hi| in [2^-480, 2^480]`, and `|Lo| <= u |Hi|` where `u = 2^-53`.
2. **Inclusion invariant:** the exact real value `V*` it represents lies in `[Hi + Lo - Err, Hi + Lo + Err]`.

Per-step bounds (derived in [TRI3TRI3_DOUBLE_WORD.md](TRI3TRI3_DOUBLE_WORD.md) §2–3; `Eps2 = 2^-100 = 64 u^2`, `ErrUp = 1 + 2^-48 = 1 + 32 u`, `ErrFloor = 2^-1000`):
- **Coordinate differences (`DoubleWord.Diff`):** exact `TwoSum(p, -q)` with `Err = 0`. Valid whenever `|Hi| == 0` or `|Hi| in [2^-480, 2^480]` (which covers all valid CDT inputs `|coord| <= 1e70`, since `|dx| <= 2e70 << 2^480 ~= 3.12e144`, and down to coordinate scales around `2^-188 ~= 2.5e-57` where the `O(2^-104 * scale^2)` quotient residual in `Div` stays above `2^-480`; smaller scales cleanly hit `Invalid` and fall back to `IntersectionExact`).
- **Products (`abx * cdy`, `aby * cdx`, `acx * cdy`, `acy * cdx`, `t * abx`, `t * aby`):** exact Dekker `TwoProduct` on heads plus rounded cross terms (`<= 10 u^2 |xh yh| < Eps2 |xh yh|`, per [TRI3TRI3_DOUBLE_WORD.md](TRI3TRI3_DOUBLE_WORD.md) §3.2), propagated operand error `(|x| ey + |y| ex + ex ey + Eps2 |xh yh|) * ErrUp`, floored at `ErrFloor` if an operand had `Err > 0`.
- **Differences & sums (`den`, `num`, `Of(a.x) + t * abx`, `Of(a.y) + t * aby`):** 4-`TwoSum` double-word addition (`<= 3.4 u^2 (|xh| + |yh|) < Eps2 (|xh| + |yh|)`), propagated error `(ex + ey + Eps2 (|xh| + |yh|)) * ErrUp`.
- **Quotient (`t = Div(num, den)`):** two-step quotient `q = TwoSum(q1, q2)` certified purely from the residual `res = num - den * q`:
  ```
  Err(t) = (res.Mag + res.Err) / (|den.Hi| - |den.Lo| - den.Err) * ErrUp   (floored at ErrFloor when res.Err > 0)
  ```
  guarded by `den.Err <= 0.25 * |den.Hi|` and `|den.Hi| - |den.Lo| - den.Err > 0` (else `Invalid`). Notice that `t.IsValid` **certifies `den* != 0`** (parallel or nearly-parallel lines whose determinant cancels within `4 * den.Err` yield `Invalid` and fall back).
- **Typical precision:** for general-position crossings (`|den| ~ |ab| * |cd|`), `Err(x) ~ 10^-29 * (|ax| + |t * abx|)` (`~ 2^-96`), roughly 43 bits below half an ulp of `double` (`2^-53 * |x|`).

## 4. Rounding certification & bit-identity with `RatioToDouble`

**Theorem.** Whenever `TryIntersectionFast(a, b, c, d, out result)` returns `true`, `result` has the exact same IEEE-754 bits as `IntersectionExact(a, b, c, d)`.

*Proof.* Consider coordinate `X*` represented by `x = (Hi, Lo, Err)` (the argument for `Y*` is identical).
1. **Exact zero:** If `Hi == 0`, `RoundsTo` returns `true` only when `Lo == 0 && Err == 0`, so `X* = 0` exactly and `RoundsTo` sets `rx = +0.0` (positive zero). `IntersectionExact` passes `xn = 0` to `RatioToDouble`, which returns `+0.0` (`if (num.IsZero) return 0;`). Bits match. (In `TryIntersectionFast`, `den.Err > 0` propagates via `ErrFloor = 2^-1000` so every exact-zero crossing coordinate has `Err >= 2^-1000 > 0` and falls back to `IntersectionExact`.)
2. **Non-zero normal value:** Otherwise `x.IsValid` guarantees `|Hi| in [2^-480, 2^480]`. Let `above = ulp^+(|Hi|)` be the spacing to the next `double` away from zero, and `below = ulp^-(|Hi|)` (`above / 2` when `|Hi|` is a power of two, else `above`). `RoundsTo` requires:
   ```
   fl(|Lo| + Err) < 0.5 * below.
   ```
   Because `M = 0.5 * below` is an exact power of two (`2^(e - 53)` or `2^(e - 54)` in normal range) and IEEE-754 round-to-nearest-even `fl(.)` is monotonically non-decreasing, any real sum `|Lo| + Err >= M` rounds to `fl(|Lo| + Err) >= fl(M) = M`. By contrapositive, `fl(|Lo| + Err) < M` implies the **exact** inequality `|Lo| + Err < 0.5 * below`.
3. Therefore `|X* - Hi| <= |Lo| + Err < 0.5 * below <= 0.5 * above`: `X*` is strictly closer to `Hi` than to either adjacent `double` (so `X*` cannot be a midpoint tie), hence `RN(X*) = Hi`.
4. Since `|Hi| in [2^-480, 2^480]` and `|X* - Hi| < 0.5 * ulp(Hi)`, `|X*|` lies strictly inside `(2^-481, 2^481) subset [2^-1022, 2^1024)` (normal range, no subnormal double-rounding and no overflow). On every normal value, `RatioToDouble` computes the exact 53-bit significand with sticky remainder rounded to nearest, ties to even, followed by an exact `ScaleB`, which equals `RN(X*) = Hi` with the same sign bit. QED.

**What falls back to `IntersectionExact`:**
- Exact midpoint ties (`X*` halfway between two adjacent `double`s) and near-ties within `Err` of a midpoint.
- Every crossing with an exact zero coordinate (`X* = 0` or `Y* = 0`), because `Err >= ErrFloor = 2^-1000 > 0` makes `RoundsTo` fall back to `IntersectionExact` (which returns `+0.0`).
- Nearly parallel / ill-conditioned crossings where `den` cancels by more than ~50 bits (`den.Err > 0.25 * |den.Hi|` or `Err(x) >= 0.5 * below`).
- Subnormal or out-of-range coordinates/products (`|Hi| < 2^-480` or `|Hi| > 2^480`, e.g. scale `< 2^-188` where the `O(2^-104 * scale^2)` residual in `Div` drops below `2^-480`, `< 2^-240` where `den` itself drops below `2^-480`, or `> 2^239`; note that CDT's coordinate limit `1e70 ~= 2^232.5` satisfies `(2e70)^2 * 2 = 8e140 < 2^480 ~= 3.12e144`).

## 5. Observability & testing

- `Builder.WorkIntersectionCalls` and `Builder.WorkIntersectionFallbacks` record total calls and exact-fallback count in `Builder.Cross(...)`.
- `Builder.ForceIntersectionFallback` forces the `BigInteger` path for differential mesh verification.
- `ConstrainedDelaunayMesh2IntersectionFilterTests` tests:
  - Differential bit-identity (`DoubleToInt64Bits`) of `TryIntersectionFast` / `Intersection` vs `IntersectionExact` across random, UTM (`5e5, 5.7e6`), large (`2^220`, `1e68`, overflow at `2^245`), tiny (`2^-180`, `2^-260`, subnormal `2^-1030`), subnormal-mixed, out-of-range offsets (`2^481`), mixed-scale (`DoubleWord.Diff` cancellation cases), exact/signed zero, exact midpoint ties (even & odd mantissas, power-of-two lower boundary `1 - 2^-54`), near-ties (`+- 2^-60..2^-105` and `0.75 * 2^-100` from midpoint), near-parallel lines (condition number `2^20`–`2^52`), and `Similarity.All2D()` transforms.
  - Fallback share (`WorkIntersectionFallbacks / WorkIntersectionCalls < 1%`, in fact 0% on generic `crossings`).
  - Bit-identical hashes with `ForceIntersectionFallback = true` vs `false` on `crossings300`, `crossings600lock`, and reuse/parallel runs.
  - Hand mutants listed in the PR body, each verified killed by a dedicated input.
