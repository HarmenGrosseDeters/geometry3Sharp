// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// #2371 (PR 2): differential, constructed near-midpoint, boundary, procedural flat-face, and invariance tests for
// CoreMath.Atan2's tiny-ratio fast exit (x > 0, |y / x| <= 2^-53; docs/internal/design/COREMATH_ATAN2_TINY_RATIO.md).
using System;
using System.Numerics;
using System.Text;
using g3;
using g3.CoreMathPort;
using geometry3Sharp.Tests;
using Xunit;

namespace g3.Tests
{
    public class CoreMathAtan2TinyRatioTests
    {
        static ulong Bits(double d) { return (ulong)BitConverter.DoubleToInt64Bits(d); }
        static double FromBits(ulong b) { return BitConverter.Int64BitsToDouble((long)b); }

        static ulong SplitMix(ref ulong s)
        {
            ulong z = (s += 0x9E3779B97F4A7C15UL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        // Constructs a binary64 pair (y, x) with x > 0 and y / x strictly above L(d) by the minimal integer step N = 1
        // for d = Md * 2^(ed - 52) (2^52 + 1 <= Md <= 2^53 - 1), solving 2^54 * Ma - (2 * Md - 1) * Mx = 1 with
        // 2^52 <= Ma, Mx < 2^53 (returns false if no solution exists for this Md).
        static bool TryConstructMinimalGapPair(int ed, ulong md, int ex, out double y, out double x)
        {
            y = 0; x = 0;
            BigInteger k = new BigInteger(2) * md - 1;
            BigInteger mod = BigInteger.One << 54;
            // Modular inverse of odd k mod 2^54 via Newton lifting (2^54 has phi = 2^53)
            BigInteger inv = 1;
            for (int step = 0; step < 6; ++step)
                inv = (inv * (2 - k * inv)) & (mod - 1);
            BigInteger mxBig = (mod - inv) & (mod - 1);
            if (mxBig < (BigInteger.One << 52) || mxBig >= (BigInteger.One << 53))
                return false;
            BigInteger maBig = (k * mxBig + 1) >> 54;
            if (maBig < (BigInteger.One << 52) || maBig >= (BigInteger.One << 53))
                return false;
            int ey = ex + ed + 1;
            if (ex < -1022 || ex > 1023 || ey < -1022 || ey > 1023)
                return false;
            ulong ux = ((ulong)(ex + 1023) << 52) | ((ulong)mxBig & 0xFFFFFFFFFFFFFUL);
            ulong uy = ((ulong)(ey + 1023) << 52) | ((ulong)maBig & 0xFFFFFFFFFFFFFUL);
            x = FromBits(ux);
            y = FromBits(uy);
            return true;
        }

        static void AssertBitIdentical(double y, double x, bool checkReference, string context)
        {
            double got = CoreMath.Atan2(y, x);
            double acc = CoreMath.Atan2Accurate(y, x);
            Assert.True(Bits(got) == Bits(acc),
                $"{context}: atan2({Bits(y):X16}, {Bits(x):X16}) got {Bits(got):X16} ({got:R}) != accurate {Bits(acc):X16} ({acc:R})");
            if (checkReference) {
                double want = CoreMathReference.Atan2(y, x);
                Assert.True(Bits(got) == Bits(want),
                    $"{context}: atan2({Bits(y):X16}, {Bits(x):X16}) got {Bits(got):X16} ({got:R}) != reference {Bits(want):X16} ({want:R})");
            }
        }

        [Fact]
        public void ConstructedNearMidpointAndBoundaryCases_BitIdenticalToAccurateAndReference()
        {
            // 1. Threshold 2^-52 counterexample (e_d = -53): RN(y/x) = 0x3caffffffffffff4 != RN(atan) = 0x3caffffffffffff3.
            //    Kills any mutant that widens the fast-exit threshold from 53 << 52 to 52 << 52.
            double y52 = FromBits(0x3cbc28f5c28f5c1eUL);
            double x52 = FromBits(0x3ffc28f5c28f5c29UL);
            Assert.Equal(0x3caffffffffffff4UL, Bits(y52 / x52));
            Assert.Equal(0x3caffffffffffff3UL, Bits(CoreMath.Atan2(y52, x52)));
            AssertBitIdentical(y52, x52, true, "2^-52 counterexample (+)");
            AssertBitIdentical(-y52, x52, true, "2^-52 counterexample (-)");

            // 2. Subnormal-to-normal boundary |d| == 2^-1022 (exact midpoint tie q == L(2^-1022)):
            //    RN(y/x) = 2^-1022 (0x0010000000000000), RN(atan) = 2^-1022 - 2^-1074 (0x000fffffffffffff)
            //    because atan(q) = q - q^3/3 + ... < q = L(2^-1022) by ~2^-3068 (below CoreMathReference's ~200-bit
            //    margin, so checked against the exact analytic bits and Atan2Accurate).
            //    Kills relaxing `ad > (1ul << 52)` to `ad >= (1ul << 52)`.
            double yMinNormTie = FromBits(0x001FFFFFFFFFFFFFUL);
            Assert.Equal(0x0010000000000000UL, Bits(yMinNormTie / 2.0));
            Assert.Equal(0x000FFFFFFFFFFFFFUL, Bits(CoreMath.Atan2(yMinNormTie, 2.0)));
            Assert.Equal(0x800FFFFFFFFFFFFFUL, Bits(CoreMath.Atan2(-yMinNormTie, 2.0)));
            AssertBitIdentical(yMinNormTie, 2.0, false, "min-normal boundary tie (+)");
            AssertBitIdentical(-yMinNormTie, 2.0, false, "min-normal boundary tie (-)");

            // 3. Subnormal exact ties: (4k-1)*2^-1074 / 2.0 rounds to even 2k*2^-1074, while atan rounds down to (2k-1)*2^-1074.
            //    Kills removing the subnormal guard.
            foreach (ulong odd in new ulong[] { 3, 7, 11, 0x000000000000FFFFUL, 0x000FFFFFFFFFFFFFUL }) {
                double ySub = FromBits(odd);
                ulong expectedSub = odd >> 1; // floor((odd / 2)) since atan(odd/2 * 2^-1074) < (odd/2) * 2^-1074
                Assert.Equal(expectedSub, Bits(CoreMath.Atan2(ySub, 2.0)));
                Assert.Equal(expectedSub | (1UL << 63), Bits(CoreMath.Atan2(-ySub, 2.0)));
                AssertBitIdentical(ySub, 2.0, false, $"subnormal tie {odd:X} (+)");
                AssertBitIdentical(-ySub, 2.0, false, $"subnormal tie {odd:X} (-)");
            }

            // 4. Underflow to signed zero (including exact tie 2^-1075 -> ±0.0): kills losing sign bit on ad == 0.
            double[] underflowY = { FromBits(0x0010000000000000UL), FromBits(1), Math.Pow(2, -1000) };
            double[] underflowX = { Math.Pow(2, 53), 2.0, Math.Pow(2, 100) };
            for (int i = 0; i < underflowY.Length; ++i) {
                Assert.Equal(0x0000000000000000UL, Bits(CoreMath.Atan2(underflowY[i], underflowX[i])));
                Assert.Equal(0x8000000000000000UL, Bits(CoreMath.Atan2(-underflowY[i], underflowX[i])));
                AssertBitIdentical(underflowY[i], underflowX[i], false, $"underflow {i} (+)");
                AssertBitIdentical(-underflowY[i], underflowX[i], false, $"underflow {i} (-)");
            }

            // 5. Wrong quadrant (x < 0) and |y| > x (GT == 1): kills dropping `sx == 0` or `GT == 0`.
            foreach (double sy in new[] { 1.0, -1.0 }) {
                AssertBitIdentical(sy * Math.Pow(2, -60), -1.0, true, "x < 0");
                AssertBitIdentical(sy * Math.Pow(2, -100), -Math.Pow(2, 10), true, "x < 0 tiny");
                AssertBitIdentical(sy * 1.0, Math.Pow(2, -60), true, "|y| > x, x > 0");
                AssertBitIdentical(sy * 1.0, -Math.Pow(2, -60), true, "|y| > x, x < 0");
            }

            // 6. Exact power-of-two boundaries and extreme exponents (where Dekker split would overflow/underflow).
            AssertBitIdentical(Math.Pow(2, -53), 1.0, true, "exact 2^-53 (+)");
            AssertBitIdentical(-Math.Pow(2, -53), 1.0, true, "exact 2^-53 (-)");
            AssertBitIdentical(FromBits(0x3CA8000000000000UL), 1.5, true, "exact 1.5*2^-53 / 1.5");
            AssertBitIdentical(double.MaxValue * Math.Pow(2, -54), double.MaxValue, true, "max exponent (+)");
            AssertBitIdentical(-double.MaxValue * Math.Pow(2, -54), double.MaxValue, true, "max exponent (-)");
            AssertBitIdentical(FromBits(1), Math.Pow(2, -900), true, "subnormal y, normal d (+)");
            AssertBitIdentical(-FromBits(1), Math.Pow(2, -900), true, "subnormal y, normal d (-)");

            // 7. Constructed minimal-gap (N = 1) near-midpoint pairs across binades e_d in {-53, -54, -55, -60, -500, -1021, -1022}.
            int constructed = 0;
            int[] eds = { -53, -54, -55, -60, -500, -1021, -1022 };
            int[] exs = { 0, 0, 0, 20, 400, 0, 0 };
            for (int k = 0; k < eds.Length; ++k) {
                int foundInBinade = 0;
                for (ulong delta = 0; delta < 256 && foundInBinade < 4; ++delta) {
                    ulong md = ((1UL << 53) - 1) - delta;
                    if (TryConstructMinimalGapPair(eds[k], md, exs[k], out double y, out double x)) {
                        // Self-check that y / x rounds to the targeted d = md * 2^(eds[k] - 52) (gap >= 2^-54 ulp(d) above L(d))
                        ulong expectedDBits = ((ulong)(eds[k] + 1023) << 52) | (md & 0xFFFFFFFFFFFFFUL);
                        Assert.Equal(expectedDBits, Bits(y / x));
                        AssertBitIdentical(y, x, true, $"N=1 ed={eds[k]} delta={delta} (+)");
                        AssertBitIdentical(-y, x, true, $"N=1 ed={eds[k]} delta={delta} (-)");
                        foundInBinade++;
                        constructed += 2;
                    }
                }
                Assert.True(foundInBinade >= 2, $"expected >= 2 minimal-gap pairs in binade {eds[k]}");
            }
            Assert.True(constructed >= 28);
        }

        [Fact]
        public void TinyRatio_DifferentialAgainstAccurateAndReference_AcrossFullExponentRange()
        {
            ulong s = 0x2371A7A20001UL;
            var bad = new StringBuilder();
            int mismatches = 0;
            const int N = 20000;
            for (int i = 0; i < N; ++i) {
                int ex = (int)(SplitMix(ref s) % 2046) - 1022;      // [-1022, 1023]
                int shift;
                switch (i % 5) {
                    case 0: shift = 53 + (int)(SplitMix(ref s) % 4); break;       // right at the 2^-53..2^-56 threshold
                    case 1: shift = 53 + (int)(SplitMix(ref s) % 50); break;      // 2^-53..2^-102 (Tint rational range)
                    case 2: shift = 96 + (int)(SplitMix(ref s) % 400); break;     // deep tiny ratios
                    case 3: shift = 52; break;                                    // just outside threshold
                    default: shift = (int)(SplitMix(ref s) % 1200); break;        // full range including underflow
                }
                int ey = ex - shift;
                double x = FromBits(((ulong)(ex + 1023) << 52) | (SplitMix(ref s) & 0xFFFFFFFFFFFFFUL));
                double y;
                if (ey >= -1022) {
                    y = FromBits(((ulong)(ey + 1023) << 52) | (SplitMix(ref s) & 0xFFFFFFFFFFFFFUL));
                } else if (ey >= -1074) {
                    int bit = ey + 1074;
                    ulong sub = (1UL << bit) | (SplitMix(ref s) & ((1UL << bit) - 1));
                    y = FromBits(sub);
                } else {
                    y = FromBits(1UL + (SplitMix(ref s) % 15));
                }
                if ((i & 1) != 0) y = -y;
                if ((i % 17) == 0) x = -x;
                if ((i % 23) == 0) { double tmp = x; x = y; y = tmp; }

                double got = CoreMath.Atan2(y, x);
                double acc = CoreMath.Atan2Accurate(y, x);
                if (Bits(got) != Bits(acc)) {
                    mismatches++;
                    if (mismatches <= 5)
                        bad.AppendLine($"i={i} atan2({Bits(y):X16}, {Bits(x):X16}): got {Bits(got):X16}, acc {Bits(acc):X16}");
                }
                // Stride 53 is coprime to both 5 (shift regimes) and 2 (sign of y) so all regimes and signs hit CoreMathReference
                if ((i % 53) == 0) {
                    ulong ad = Bits(y / x) & 0x7FFFFFFFFFFFFFFFUL;
                    if (ad == 0 || ad > (1UL << 52)) {
                        double want = CoreMathReference.Atan2(y, x);
                        if (Bits(got) != Bits(want)) {
                            mismatches++;
                            if (mismatches <= 5)
                                bad.AppendLine($"i={i} ref atan2({Bits(y):X16}, {Bits(x):X16}): got {Bits(got):X16}, ref {Bits(want):X16}");
                        }
                    }
                }
            }
            Assert.True(mismatches == 0, $"{mismatches} mismatches in {N} pairs:\n{bad}");
        }

        // Procedural flat-face near-coplanar mesh test (mirrors the #2371 1087141 diagnosis):
        // query points 1e-16 / -1e-16 / 1e-17 off the z = 1 flat face so TriSolidAngle and FastWindingNumber hit
        // CoreMath.Atan2 with tiny ratios |top / bottom| <= 2^-53 on thousands of triangles.
        [Fact]
        public void ProceduralFlatFaceNearCoplanarTriangles_TriSolidAngleAndFastWinding_BitIdentical()
        {
            DMesh3 box = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)),
                EdgeVertices = 16
            }.Generate().MakeDMesh();

            DMeshAABBTree3 tree = new DMeshAABBTree3(box, true);
            tree.FastWindingNumber(Vector3d.Zero); // build fast-winding cache

            (Vector3d p, bool inside)[] queries = {
                (new Vector3d(0.37, 0.61, 1.0 + 2.2204460492503131e-16), false),
                (new Vector3d(0.37, 0.61, 1.0 - 1.1102230246251565e-16), true),
                (new Vector3d(0.12, 0.83, 1.0 + 4.4408920985006262e-16), false),
                (new Vector3d(0.89, 0.24, 1.0 - 2.2204460492503131e-16), true),
                (new Vector3d(0.51, 0.49, 0.0 + 1e-17), true),
                (new Vector3d(0.51, 0.49, 0.0 - 1e-17), false),
            };

            int tinyRatioHits = 0;
            foreach (var q in queries) {
                Vector3d p = q.p;
                double sumFast = 0.0, sumAcc = 0.0;
                foreach (int tid in box.TriangleIndices()) {
                    Index3i tv = box.GetTriangle(tid);
                    Vector3d va = box.GetVertex(tv.a), vb = box.GetVertex(tv.b), vc = box.GetVertex(tv.c);
                    Vector3d a = va - p, b = vb - p, c = vc - p;
                    double la = a.Length, lb = b.Length, lc = c.Length;
                    double bottom = (la * lb * lc) + a.Dot(ref b) * lc + b.Dot(ref c) * la + c.Dot(ref a) * lb;
                    double top = a.x * (b.y * c.z - c.y * b.z) - a.y * (b.x * c.z - c.x * b.z) + a.z * (b.x * c.y - c.x * b.y);

                    double gotAtan = CoreMath.Atan2(top, bottom);
                    double accAtan = (top == 0.0 || bottom == 0.0) ? gotAtan : CoreMath.Atan2Accurate(top, bottom);
                    Assert.Equal(Bits(accAtan), Bits(gotAtan));

                    if (bottom > 0.0 && top != 0.0 && Math.Abs(top / bottom) <= Math.Pow(2, -53))
                        tinyRatioHits++;

                    double sa = MathUtil.TriSolidAngle(va, vb, vc, ref p);
                    Assert.Equal(Bits(2.0 * accAtan), Bits(sa));
                    sumFast += sa / MathUtil.FourPI;
                    sumAcc += (2.0 * accAtan) / MathUtil.FourPI;
                }
                Assert.Equal(Bits(sumAcc), Bits(sumFast));
                Assert.True(!double.IsNaN(sumFast) && !double.IsInfinity(sumFast));
                Assert.True(q.inside ? (sumFast > 0.5 && sumFast < 1.5) : (sumFast > -0.5 && sumFast < 0.5),
                    $"exact winding sum {sumFast} expected {(q.inside ? "inside (~1)" : "outside (~0)")}");

                // Exercise DMeshAABBTree3.FastWindingNumber (SIMD FastWindingLeafKernel vs scalar reference path)
                tree.FastWindingForceScalar = false;
                double fwnVec = tree.FastWindingNumber(p);
                tree.FastWindingForceScalar = true;
                double fwnScalar = tree.FastWindingNumber(p);
                Assert.Equal(Bits(fwnScalar), Bits(fwnVec));
                Assert.True(q.inside ? (fwnVec > 0.5 && fwnVec < 1.5) : (fwnVec > -0.5 && fwnVec < 0.5),
                    $"FastWindingNumber {fwnVec} expected {(q.inside ? "inside (~1)" : "outside (~0)")}");
            }
            Assert.True(tinyRatioHits >= 1000, $"expected >= 1000 tiny-ratio near-coplanar hits, got {tinyRatioHits}");
        }

        // Invariance over Similarity.All(): exact 2^k scales give bit-identical Atan2 and TriSolidAngle on near-coplanar triangles.
        [Fact]
        public void TinyRatio_UnderSimilarityAll_ExactScalesBitIdentical()
        {
            double[] ys = { Math.Pow(2, -53), -Math.Pow(2, -53), Math.Pow(2, -60), -Math.Pow(2, -80), FromBits(0x3cbc28f5c28f5c1eUL) };
            double[] xs = { 1.0, 1.0, 1.375, 0.75, FromBits(0x3ffc28f5c28f5c29UL) };

            Vector3d va = new Vector3d(0, 0, 1), vb = new Vector3d(1, 0, 1), vc = new Vector3d(0, 1, 1);
            Vector3d p = new Vector3d(0.3, 0.3, 1.0 + 1e-16);
            double baseSa = MathUtil.TriSolidAngle(va, vb, vc, ref p);

            int exactFrames = 0;
            foreach (Similarity sim in Similarity.All()) {
                Vector3d ta = sim.Apply(va), tb = sim.Apply(vb), tc = sim.Apply(vc), tp = sim.Apply(p);
                double sa = MathUtil.TriSolidAngle(ta, tb, tc, ref tp);
                Assert.True(!double.IsNaN(sa) && !double.IsInfinity(sa), $"{sim.Name}: non-finite solid angle");
                if (sim.IsExact) {
                    exactFrames++;
                    Assert.Equal(Bits(baseSa), Bits(sa));
                    for (int i = 0; i < ys.Length; ++i) {
                        double sy = ys[i] * sim.Scale;
                        double sx = xs[i] * sim.Scale;
                        Assert.Equal(Bits(CoreMath.Atan2(ys[i], xs[i])), Bits(CoreMath.Atan2(sy, sx)));
                    }
                }
            }
            Assert.True(exactFrames >= 3);
        }
    }
}
