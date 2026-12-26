# Correct Rounding of `CoreMath.Atan2` for Tiny Ratios (`|y / x| <= 2^-53`)

Issue: `#2371` (PR 2). Code: `math/CoreMath/CoreMathAtan2.cs` (`CoreMath.Atan2`).

## Goal

When `x > 0` and `|y| / x <= 2^-53`, `CoreMath.Atan2` previously routed directly into the 192-bit `Tint` rational fallback `Atan2Accurate`. In `FastWindingLeafKernel` / `TriSolidAngle` on near-coplanar triangles (`#2371`), 78.9% of `Atan2` calls fell into this branch.

This note proves that in IEEE 754 binary64 round-to-nearest-even (`RN`), `RN(atan(y / x)) == RN(y / x)` bit-for-bit whenever `x > 0`, `y != 0` (both finite), `dxy >= 53 << 52` with `|y| <= x`, and `d = RN(y / x)` satisfies either `d == 0` (signed zero) or `|d| > 2^-1022`. No FMA and no Dekker remainder check are needed, and every excluded boundary has an explicit counterexample.

## 1. Domain of the Guard

Before line 746, `asAtan2Special` has already handled `y == ±0`, `x == ±0`, `NaN`, and `±Inf`. Thus both `y` and `x` are finite and nonzero, with unsigned magnitudes `aiy`, `aix` in `[1, 0x7fefffffffffffff]`.

Inside `if (dxy >= 53ul << 52)` with `sx == 0` (`x > 0`) and `GT == 0` (`aiy <= aix`), we have `aix - aiy >= 53 << 52`. Write `aix = (ex << 52) + mx` and `aiy = (ey << 52) + my` (`0 <= mx, my < 2^52`):

- **Both normal (`ex >= 1`, `ey >= 1`):** either `ex - ey == 53` and `mx >= my`, giving `|y| / x = 2^-53 * (2^52 + my) / (2^52 + mx) <= 2^-53`, or `ex - ey >= 54`, giving `|y| / x < 2^-54 * 2 = 2^-53`.
- **`y` subnormal (`ey == 0`, `1 <= my < 2^52`), `x` normal (`ex >= 53`):** if `ex == 53` then `mx >= my >= 1`, so `|y| / x = 2^-52 * (my / 2^52) / (1 + mx / 2^52) < 2^-52 * 0.5 = 2^-53`; if `ex >= 54` then `|y| < 2^-1022` and `x >= 2^-969`, so `|y| / x < 2^-53`.
- **Both subnormal:** `aix - aiy < 2^52 < 53 << 52`, impossible.

Therefore, in every case entering the fast exit, `0 < |y| / x <= 2^-53` and `0 <= |d| <= 2^-53`.

## 2. Sign Symmetry and Series Bound

Both `atan(q)` and IEEE 754 `RN` are odd functions, and `(-y) / x == -(y / x)` bit-for-bit. Without loss of generality let `a = |y| > 0`, `x > 0`, `q = a / x > 0`, and `d = RN(q) >= 0`.

By the alternating Taylor series `atan(q) = q - q^3/3 + q^5/5 - ...` for `0 < q < 1`:

$$0 < q - \arctan(q) < \frac{q^3}{3}.$$

In particular, `atan(q) < q <= U(d)` (where `U(d)` is the upper rounding boundary of `d`), so `atan(q)` can never round up past `d`. It rounds to `d` whenever `atan(q) > L(d)`, where `L(d)` is the midpoint between `d` and its predecessor `d^-`.

## 3. Exact Cases

### Case A: Underflow to Signed Zero (`ad == 0`)

If `d = RN(y / x)` is `±0.0`, then `q = |y| / x <= 2^-1075` (exact midpoint `2^-1075` rounds to even `0.0`). Since `0 < atan(q) < q <= 2^-1075`, `atan(q)` is strictly closer to `0` than to `2^-1074`, so `RN(atan(y / x)) = d` with the exact sign of `y`.

### Case B: Normal `d` with `2^-1022 < |d| <= 2^-53` (`ad > 1 << 52`)

Normalize `a = M_a * 2^(e_a - 52)` and `x = M_x * 2^(e_x - 52)` with integers `2^52 <= M_a, M_x < 2^53` (this holds for subnormal `a` or `x` as well, by shifting the leading 1 bit to position 52). Write `d = M_d * 2^(e_d - 52)` with `2^52 <= M_d < 2^53` and `-1022 <= e_d <= -53`.

- **Subcase B1: `d` is a power of two (`M_d = 2^52`, `e_d >= -1021`).**
  Since `e_d >= -1021` (`d = 2^-1022` is excluded by `ad > 1 << 52`), the predecessor is `d^- = d - 2^(e_d - 53)` and `L(d) = (1 - 2^-54) * 2^e_d`. Any binary64 quotient `q < 2^e_d` has either `e_a - e_x <= e_d - 1` (so `q <= (2^53 - 1)/2^52 * 2^(e_d - 1) = (1 - 2^-53) * 2^e_d`) or `e_a - e_x == e_d` with `M_a <= M_x - 1` (so `q <= (2^53 - 2)/(2^53 - 1) * 2^e_d < (1 - 2^-53) * 2^e_d`). In both cases `q < L(d)`, contradicting `d = RN(q)`. Hence `q >= d`, so `q - L(d) >= 2^(e_d - 54)`, while `q^3 / 3 < (2^(e_d + 1))^3 / 3 = (8/3) * 2^(3 e_d) <= (8/3) * 2^(e_d - 106) << 2^(e_d - 54)`. Thus `atan(q) > L(d)`.

- **Subcase B2: `d` is not a power of two (`2^52 + 1 <= M_d <= 2^53 - 1`).**
  Since `d <= 2^-53` and `d` is not a power of two, `e_d <= -54`. Here `L(d) = (2 M_d - 1) * 2^(e_d - 53)` and `2^e_d < L(d) <= q < 2^(e_d + 1)`. Because `1/2 < M_a / M_x < 2`, we must have `e_a - e_x` in `{e_d, e_d + 1}`. Let `k = 53 + (e_a - e_x - e_d)` in `{53, 54}`; then:

  $$q - L(d) = 2^{e_d - 53} \cdot \frac{2^k M_a - (2 M_d - 1) M_x}{M_x}.$$

  Let `N = 2^k M_a - (2 M_d - 1) M_x` (an integer `>= 0`). Because `2 M_d - 1` is odd and `0 < M_x < 2^53 <= 2^k`, `2^k` cannot divide `(2 M_d - 1) M_x`, so `N != 0` and therefore `N >= 1` (standard binary64 quotient midpoint-gap property; cf. Markstein / Muller et al., *Handbook of Floating-Point Arithmetic*). Hence:

  $$q - L(d) = \frac{N}{M_x} \cdot 2^{e_d - 53} \ge \frac{1}{2^{53} - 1} \cdot 2^{e_d - 53} > 2^{e_d - 106}.$$

  Meanwhile, since `q < 2^(e_d + 1)` and `e_d <= -54` (`2 e_d + 106 <= -2`):

  $$q - \arctan(q) < \frac{q^3}{3} < \frac{8}{3} \cdot 2^{3 e_d} = \frac{8}{3} \cdot 2^{2 e_d + 106} \cdot 2^{e_d - 106} \le \frac{2}{3} \cdot 2^{e_d - 106} < 2^{e_d - 106} < q - L(d).$$

  Therefore `L(d) < atan(q) < q <= U(d)`, so `RN(atan(q)) = d`.

### Case C: Subnormals and `|d| == 2^-1022` (`0 < ad <= 1 << 52`)

Excluded by `ad == 0 || ad > (1ul << 52)` and routed to `Atan2Accurate`.

## 4. Tightness Counterexamples

Every guard in the fast exit is tight:

| Guard violated | Explicit binary64 input `(y, x)` | `RN(y / x)` | `RN(atan(y / x))` | Why it differs |
|---|---|---|---|---|
| Threshold `53 << 52` widened to `52 << 52` (`2^-52`) | `(0x3cbc28f5c28f5c1e, 0x3ffc28f5c28f5c29)` | `0x3caffffffffffff4` | `0x3caffffffffffff3` | `e_d = -53`: `q - L(d) = 1.555e-48 < q^3/3 = 3.649e-48` |
| Boundary `ad > 1 << 52` relaxed to `ad >= 1 << 52` | `(0x001fffffffffffff, 2.0)` | `0x0010000000000000` (`2^-1022`) | `0x000fffffffffffff` | `L(2^-1022) = 2^-1022 - 2^-1075 = q` exactly; `RN` ties to even `2^-1022`, `atan(q) < q` rounds down |
| Subnormal guard removed | `(0x0000000000000003, 2.0)` | `0x0000000000000002` | `0x0000000000000001` | `q = 1.5 * 2^-1074` ties to even `2 * 2^-1074`, `atan(q) < q` rounds down |
| `sx == 0` removed | `(2^-60, -1.0)` | `-2^-60` | `+pi` | Wrong quadrant (`x < 0`) |
| `GT == 0` removed | `(1.0, 2^-60)` | `2^60` | `+pi/2` | `|y| > x` |
| Return `+0.0` instead of `d` on `ad == 0` | `(-2^-1000, 2^100)` | `-0.0` (`0x8000000000000000`) | `-0.0` | Loses sign bit on negative underflow |

Because no binary64 input with `2^-1022 < |d| <= 2^-53` can ever violate `L(d) < atan(q) < U(d)`, a Dekker remainder check inside this regime would be mathematically dead code (and an unkillable mutant). The fast exit uses one IEEE 754 binary64 division and integer bit tests only, so it is bit-identical across `net10.0` and `net48` and immune to Dekker split overflow (`|x| > 2^996`) or underflow (`|y| < 2^-969`).
