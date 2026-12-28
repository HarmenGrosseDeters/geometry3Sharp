# Decisions by the fast winding number with one arc tangent (#2429)

`DMeshAABBTree3.FastWindingFor(p, t)` compares with `t` and `-t` as `FastWindingNumber(p)` does, and
`FastWindingFloat(p)` is `(float)FastWindingNumber(p)`, both bit for bit. They take a third to a fifth of the time. The mesh
repair and the winding number contouring ask them where only a comparison or the stored `float` of a node follows. Code:
`spatial/DMeshAABBTreeWindingDecisions.cs`, `FastWindingLeafKernel.Multiply`. Tests: `FastWindingDecisionTests`.

## 1. What is computed

`FastWindingNumber` walks the tree. A far box adds an expansion of order 2, and each triangle of a near leaf adds
`2 atan2(top, bottom) / 4π` (Van Oosterom and Strackee, see [sources](../../sources/README.md)). On real models a point
near the surface has about 1,000 such triangles, each with its own correctly rounded `atan2`.

`atan2(top, bottom)` is the angle of the complex number `bottom + i top`, so the sum of the angles is the angle of the
product, plus full turns. The fast sum

- multiplies these numbers in four lanes, scales each product back to `|re| + |im| = 1`, counts the turns and takes one `atan2` per lane;
- visits the boxes and triangles in the order of the traversal from flat arrays, so that neighbouring leaves share a vector;
- takes the expansions of the same boxes, with one division instead of two.

It returns a number `w'` and a bound `e` of `|w' - w|`, where `w` is what `FastWindingNumber` returns. If a threshold lies
within `e` of `w'`, or `w' - e` and `w' + e` do not round to the same `float`, `FastWindingNumber` is asked. So the
outcome is the same on every machine, also where the fast sum does not exist (no 256-bit vectors, netstandard2.0).

`FastWindingBetween(p, t, t2, less)` also compares `w - less`, as the check for lost parts does (`MeshRepairMetrics.LosesAPartOrCavity`: is `p` solid only by this part?).
The difference is rounded in both sums, so it adds `1e-15 (|w'| + |less| + 1)` to the bound, more than four times that rounding.

`FastWindingWithin(p)` gives the same sum with its distance from the winding number itself, not from `FastWindingNumber`: `e` plus the bound of `FastWindingNumberWithBound`
(`(|Σ t₃| + Σ b₄)(1 + 1e-6)` over the boxes taken as a whole, and 1e-12 for the rounding). It takes the same boxes, so that bound holds for it as it does for `FastWindingNumber`, and `e` covers what lies between the two sums. It has no bound
where that one has none (`FWNBeta` below 2, padded boxes). Each `b₄` also covers that rounding moves the centroids of a box's triangles, by up to about 7e-16 of their distance `M` from the origin: `1.8e-15 M A / (4π r³)` for
their area `A` and the least distance `r`. This matters only for boxes smaller than about `1e-11 M`. `SolidBooleanPipeline.ResultCheck.WindingNumber` asks it for the questions that only need a side, and the full sum where the bound leaves a doubt.
At a point near the surface of a file of 46,000 loose triangles it takes 0.17 ms on one core, `FastWindingNumberWithBound` 0.5 ms and the full sum 3 ms.

## 2. The same terms

- **Triangles.** `top` and `bottom` are computed with the operations of `MathUtil.TriSolidAngle` in its order, so they have the same bits. A badly
  conditioned triangle therefore does not count in the bound: both sums start from the same two numbers. `TriSolidAngle` rescales where the largest
  coordinate is below 2^-100 or above 2^100. Above cannot happen (coordinates up to 2^95, points up to 8 times farther). Below, the product of the three
  lengths is under 1e-87, and the fast sum gives up.
- **Boxes.** The expansion is taken if the distance `d` is above `T = βR + 2^-48 (|p| + |c|)` and the point is not in the box. With the computed `d²`, the same number in both, `d² > High`
  implies `d > T` and `d² < Low` implies `d ≤ T`, as `High` takes the largest `|p|` allowed and both leave a margin of 1e-12. Between them `FastWindingNumber`'s own test is called. `High` is at least 1e-110, which keeps
  `d⁵` in the range that test asks for. `T²` loses the sign of `β`, so a negative or undefined `FWNBeta` always asks `FastWindingNumber`.

## 3. Full turns

`z` is the running product with its angle in (-π, π], `t` the next number. `Im = 0` with a negative real part is `+0` in `z` (0 is added), so its angle is π. In `t` that case is given up: there the point lies on the triangle, and `TriSolidAngle` returns π or -π by the sign of a zero.

A turn is counted up if `Im z ≥ 0`, `Im t ≥ 0` and the computed `Im(zt) < 0`, and down if `Im z < 0`, `Im t < 0` and `Im(zt) ≥ 0`. Both angles are in [0, π] in the first case, so their sum is in [0, 2π], and one turn is right exactly if the sum exceeds π:

- Near π, either answer is consistent: the computed product has its angle just below π without a turn or just above -π with one.
- Near 0 (both real parts positive) and near 2π (both negative) the two products in `Im(zt) = Re z Im t + Im z Re t` have the same sign, so nothing cancels and the computed sign is right.
- With one angle of each sign the sum is in (-π, π), no turn is counted, and near the ends the two products again have the same sign.
- A computed `Im(zt) = 0` that does not come from two zeros (underflow or exact cancellation) is given up.
- The scaling multiplies by `f = 1 / s`, `s = |Re(zt)| + |Im(zt)|`. It keeps every sign that counts: with `s < 1e-250` (`f` could overflow) or `0 < |Im(zt)| < 1e-250 s` (`Im(zt) f` could round to a zero, and `-0` would be taken as the angle π in place of -π) the sum is given up. That happens only within about 1e-250 of the size of the numbers from the plane or an edge of a triangle.

The second case is the mirror image.

## 4. The bound

`u = 2^-53`, `n` triangles, `m` expansions, `S = n/2 + Σ Lⱼ`, where `Lⱼ` bounds the sum of the absolute values of the parts of expansion `j` at any distance above `βR`: `|o| / (βR)² + 4 Σ|Mₖₗ| / (βR)³`, without the factor `1/4π`.

| error | bound, in units of `u S` |
|---|---|
| one complex product: each part is off by at most `2u (\|ac\| + \|bd\|)`, so the angle by `2√2 u`; the scaling adds at most `u`. Lanes that a run leaves empty count, at most 3 per run. Over all: `4.1 u · 4n / 2π` | 6 |
| four `atan2`, eight additions of angles up to `πn`, the division | 12 |
| `FastWindingNumber`'s own terms: `atan2`, the factor 2, the division by `4π` | 4 |
| `FastWindingNumber`'s additions: at most `A` along a path of the tree, each off by `u` times the absolute sum | `A` |
| the expansions, in both forms: each part has a relative error of at most `32u` | 64 |
| the fast sum of the expansions, one after the other, and the last addition | `m + 1` |

The sum is below `(90 + A + m) u S`. The code uses `1.2e-16 (200 + A + m)(S + 1)`, more than twice that. On those real models `e` is about 1e-12 to 1.2e-10; the largest difference in 48,000 queries on four web models was 1.6e-15.

`w' ± e` are rounded too. That is off by `u |w'| ≤ u S`, within the slack.

## 5. Cost

The corners of the triangles are stored once, in the order of the traversal; `FastWindingNumber` and the fast sum both read them. A box takes 56 bytes more for the fast sum, and 136 where it has an expansion: about 110 bytes per triangle, beside about 200 for the structure of `FastWindingNumber` itself. Each array is allocated once at its final size, because on a mesh of millions of triangles these arrays are larger than the mesh. They are built when a tree has been asked 32 times and once more per 1,024 triangles, so a tree that is asked rarely pays nothing. A change of the mesh or of `FWNBeta` builds them again.

Several threads may ask at once. The arrays are built under a lock, and only after the timestamp of the expansions is that of the mesh, which `FastWindingNumber` writes last. Until then a query is answered by `FastWindingNumber`.
