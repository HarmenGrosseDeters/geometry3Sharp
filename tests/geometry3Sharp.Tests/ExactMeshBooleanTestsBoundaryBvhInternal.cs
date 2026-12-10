// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 open-classification lever 1: internal structural, per-node conservatism, rounding-depth,
    /// stack-bound, and edge-case tests for BoundaryBound's BVH (separate from base-compatible tests).
    /// </summary>
    public class ExactMeshBooleanTestsBoundaryBvhInternal
    {
        static readonly BigInteger PiLowerNum = BigInteger.Parse("314159265358979323846264338327950288419716939937510582097494459");
        static readonly BigInteger PiDen = BigInteger.Pow(10, 62);

        static BigInteger ExactTermScaled(double length, double d, int shift)
        {
            if (length == 0)
                return BigInteger.Zero;
            BigInteger mL, md; int eL, ed;
            ExactPoint3.Decompose(length, out mL, out eL);
            ExactPoint3.Decompose(d, out md, out ed);
            int k1 = eL - 2 * ed + shift;
            BigInteger num1 = mL * PiDen, den1 = 4 * PiLowerNum * md * md;
            if (k1 >= 0) num1 <<= k1; else den1 <<= -k1;
            BigInteger t1 = (num1 + den1 - 1) / den1;
            int k2 = shift - ed;
            BigInteger num2 = PiDen, den2 = 2 * PiLowerNum * md;
            if (k2 >= 0) num2 <<= k2; else den2 <<= -k2;
            BigInteger t2 = (num2 + den2 - 1) / den2;
            return BigInteger.Min(t1, t2);
        }

        static bool DoubleAtLeastScaled(double v, BigInteger scaled, int shift)
        {
            if (double.IsPositiveInfinity(v))
                return true;
            if (double.IsNaN(v) || v < 0)
                return false;
            BigInteger mv; int ev;
            ExactPoint3.Decompose(v, out mv, out ev);
            int k = ev + shift;
            return k >= 0 ? (mv << k) >= scaled : mv >= (scaled << -k);
        }

        static int MeasureDepth(ExactMeshBoolean.BoundaryBound b, int k)
        {
            if (b.NodeLeft[k] < 0)
                return 0;
            return 1 + Math.Max(MeasureDepth(b, b.NodeLeft[k]), MeasureDepth(b, b.NodeRight[k]));
        }

        [Fact]
        public void BoundaryBoundBvh_EveryNodeSatisfiesContainmentPartitionDiagAndExactPerNodeBound()
        {
            var rng = new Random(24092);
            // Case 1: 120-segment hollow planar ring
            // Case 2: 64 exponentially spaced segments along X (forces spatial depth cap -> exact halving fallback)
            // Case 3: 40 coincident-centroid starburst segments (bestSpan == 0 -> exact halving fallback)
            // Case 4: 40 small segments near x=0 + 24 exponentially spaced segments (left-spine depth 28 -> sp=29)
            for (int mode = 0; mode < 4; ++mode) {
                int ns = mode == 0 ? 120 : (mode == 1 || mode == 3 ? 64 : 40);
                var segs = new Vector3d[2 * ns];
                if (mode == 0) {
                    for (int i = 0; i < ns; ++i) {
                        double a0 = 2.0 * Math.PI * i / ns, a1 = 2.0 * Math.PI * ((i + 1) % ns) / ns;
                        segs[2 * i] = new Vector3d(Math.Round(1e6 * Math.Cos(a0)), Math.Round(1e6 * Math.Sin(a0)), 0);
                        segs[2 * i + 1] = new Vector3d(Math.Round(1e6 * Math.Cos(a1)), Math.Round(1e6 * Math.Sin(a1)), 0);
                    }
                } else if (mode == 1) {
                    // Exponentially spaced powers of 2 along X: spatial midpoint splits peel small groups per level
                    // until BoundaryBvhMaxSpatialDepth (24), after which exact halving reaches depth 28.
                    for (int i = 0; i < ns; ++i) {
                        double x = Math.Pow(2, i);
                        segs[2 * i] = new Vector3d(x, 0, 0);
                        segs[2 * i + 1] = new Vector3d(x + 1, 1, 0);
                    }
                } else if (mode == 2) {
                    // Starburst: all segment midpoints are (0, 0, 0), different orientations & lengths
                    for (int i = 0; i < ns; ++i) {
                        double r = 100.0 + i * 50.0;
                        double ang = 2.0 * Math.PI * i / ns;
                        Vector3d d = new Vector3d(Math.Round(r * Math.Cos(ang)), Math.Round(r * Math.Sin(ang)), i);
                        segs[2 * i] = -d;
                        segs[2 * i + 1] = d;
                    }
                } else {
                    // 40 clustered segments in [0, 1] + 24 exponential segments x = 4^1..4^24: peels 1 per spatial
                    // level to L^24 (40 segs), then halves 40 -> 20 -> 10 -> 5 -> (2, 3), putting the deepest leaf on L^28.
                    for (int i = 0; i < 40; ++i) {
                        double x = i * (1.0 / 64.0);
                        segs[2 * i] = new Vector3d(x, 0, 0);
                        segs[2 * i + 1] = new Vector3d(x, 1, 0);
                    }
                    for (int j = 0; j < 24; ++j) {
                        double x = Math.Pow(4, j + 1);
                        int idx = 40 + j;
                        segs[2 * idx] = new Vector3d(x, 0, 0);
                        segs[2 * idx + 1] = new Vector3d(x, 1, 0);
                    }
                }

                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                Assert.NotNull(bb.NodeCount);
                Assert.Equal(ns, bb.Order.Length);

                // Verify Order is a permutation of 0..ns-1
                var seen = new bool[ns];
                for (int i = 0; i < ns; ++i) {
                    int t = bb.Order[i];
                    Assert.True(t >= 0 && t < ns && seen[t] == false, $"mode={mode}: duplicate or out-of-range Order[{i}]={t}");
                    seen[t] = true;
                }

                // Verify depth stays strictly below stack capacity 64 (and <= 53);
                // both mode 1 and mode 3 reach exact depth 28 (killing off-by-one on cap and stack size < 29).
                int depth = MeasureDepth(bb, 0);
                Assert.True(depth <= 53, $"mode={mode}: depth {depth} exceeds bound 53");
                if (mode == 1 || mode == 3) {
                    Assert.Equal(28, depth);
                    if (mode == 1) {
                        // Walk mode 1 to both its left-spine leaf (x=1, depth 27) and its deepest leaf (x=4096, depth 28),
                        // plus a pruned finite bound descending upper spatial levels.
                        double gSmall = ExactMeshBoolean.gradient_bound(new[] { 1.0, 0.0, 0.0, 2.0, 1.0, 0.0 }, 0, bb);
                        Assert.True(double.IsPositiveInfinity(gSmall), $"expected +inf at x=1 leaf, got {gSmall}");
                        double gDeepest = ExactMeshBoolean.gradient_bound(new[] { 4096.0, 0.0, 0.0, 4097.0, 1.0, 0.0 }, 0, bb);
                        Assert.True(double.IsPositiveInfinity(gDeepest), $"expected +inf at depth-28 leaf, got {gDeepest}");
                        double gMid = ExactMeshBoolean.gradient_bound(new[] { 1.0, 1e17, 0.0, 2.0, 1e17 + 1.0, 0.0 }, 0, bb);
                        Assert.True(gMid > 0 && !double.IsInfinity(gMid) && !double.IsNaN(gMid), $"expected finite positive bound, got {gMid}");
                    } else {
                        // Left spine L^28 reaches depth 28 with 28 right siblings pushed -> sp peaks at 29 (kills stack < 29).
                        double gLeftSpine = ExactMeshBoolean.gradient_bound(new[] { 0.0, 0.0, 0.0, 0.0, 1.0, 0.0 }, 0, bb);
                        Assert.True(double.IsPositiveInfinity(gLeftSpine), $"expected +inf at L^28 leaf, got {gLeftSpine}");
                        double gFarSmall = ExactMeshBoolean.gradient_bound(new[] { 0.0, 1e13, 0.0, 0.0, 1e13 + 1.0, 0.0 }, 0, bb);
                        Assert.True(gFarSmall > 0 && !double.IsInfinity(gFarSmall) && !double.IsNaN(gFarSmall), $"expected finite positive bound, got {gFarSmall}");
                    }
                }

                // Verify every node's box containment, count, diag, and length rounding bound
                int totalLeafSegs = 0;
                int nodes = bb.NodeCount.Length;
                for (int k = 0; k < nodes; ++k) {
                    int lo = bb.NodeLo[k], count = bb.NodeCount[k];
                    Assert.True(count >= 1 && lo >= 0 && lo + count <= ns);
                    if (bb.NodeLeft[k] < 0) {
                        Assert.True(count <= ExactMeshBoolean.BoundaryBvhLeafSegments);
                        totalLeafSegs += count;
                    } else {
                        int l = bb.NodeLeft[k], r = bb.NodeRight[k];
                        Assert.Equal(count, bb.NodeCount[l] + bb.NodeCount[r]);
                        Assert.Equal(lo, bb.NodeLo[l]);
                        Assert.Equal(lo + bb.NodeCount[l], bb.NodeLo[r]);
                    }

                    double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
                    double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
                    BigInteger exactLen = BigInteger.Zero;
                    const int LenShift = 120;
                    for (int ii = lo; ii < lo + count; ++ii) {
                        int t = bb.Order[ii];
                        x0 = MathUtil.MinExact(x0, bb.Boxes[6 * t]);
                        y0 = MathUtil.MinExact(y0, bb.Boxes[6 * t + 1]);
                        z0 = MathUtil.MinExact(z0, bb.Boxes[6 * t + 2]);
                        x1 = MathUtil.MaxExact(x1, bb.Boxes[6 * t + 3]);
                        y1 = MathUtil.MaxExact(y1, bb.Boxes[6 * t + 4]);
                        z1 = MathUtil.MaxExact(z1, bb.Boxes[6 * t + 5]);
                        BigInteger ml; int el;
                        ExactPoint3.Decompose(bb.Lengths[t], out ml, out el);
                        exactLen += (el + LenShift >= 0) ? (ml << (el + LenShift)) : (ml >> -(el + LenShift));
                    }
                    Assert.Equal(x0, bb.NodeBoxes[6 * k]);
                    Assert.Equal(y0, bb.NodeBoxes[6 * k + 1]);
                    Assert.Equal(z0, bb.NodeBoxes[6 * k + 2]);
                    Assert.Equal(x1, bb.NodeBoxes[6 * k + 3]);
                    Assert.Equal(y1, bb.NodeBoxes[6 * k + 4]);
                    Assert.Equal(z1, bb.NodeBoxes[6 * k + 5]);
                    Assert.Equal(ExactMeshBoolean.scaled_norm(x1 - x0, y1 - y0, z1 - z0), bb.NodeDiag[k]);

                    // NodeLen[k] * (1 + (count + 1) * u) >= exact sum of Lengths[t]
                    double lenUpper = bb.NodeLen[k] * ExactMeshBoolean.Factor(count + 2 + (count & 1));
                    Assert.True(DoubleAtLeastScaled(lenUpper, exactLen, LenShift), $"mode={mode} node={k}: NodeLen rounding exceeded c_k-1 bound");
                }
                Assert.Equal(ns, totalLeafSegs);

                // For mode 0 (planar ring), verify EVERY individual node k yields a conservative upper bound
                // >= the exact per-segment Biot-Savart sum over S_k for sample query boxes.
                if (mode == 0) {
                    double[][] boxes = {
                        new[] { -1e4, -1e4, 1e4, 1e4, 1e4, 2e4 },
                        new[] { 5e5, 0, 5e4, 5.1e5, 1e4, 6e4 },
                        new[] { 2e6, 2e6, 2e6, 2.01e6, 2.01e6, 2.01e6 }
                    };
                    foreach (double[] box in boxes) {
                        double s = bb.Size;
                        for (int c = 0; c < 6; ++c)
                            s = MathUtil.MaxExact(s, 3 * Math.Abs(box[c]));
                        double near = 1e-3 * s, slack = 1e-12 * s;
                        const int Shift = 200;
                        for (int k = 0; k < nodes; ++k) {
                            double dk = ExactMeshBoolean.box_distance(box, 0, bb.NodeBoxes, 6 * k) - slack;
                            if (!(dk >= near))
                                continue;
                            double nodeTerm = ExactMeshBoolean.far_term(bb.NodeLen[k], bb.NodeCount[k], dk) * bb.SumFactor;
                            BigInteger exactNodeSum = BigInteger.Zero;
                            for (int ii = bb.NodeLo[k]; ii < bb.NodeLo[k] + bb.NodeCount[k]; ++ii) {
                                int t = bb.Order[ii];
                                double dt = ExactMeshBoolean.box_distance(box, 0, bb.Boxes, 6 * t) - slack;
                                Assert.True(dt >= dk, $"box_distance monotonicity violated at node {k}, seg {t}: dt={dt} < dk={dk}");
                                exactNodeSum += ExactTermScaled(bb.Lengths[t], dt, Shift);
                            }
                            Assert.True(DoubleAtLeastScaled(nodeTerm, exactNodeSum, Shift),
                                $"node {k} bound {nodeTerm:R} < exact per-segment sum over S_k");
                        }
                        // Also verify gradient_bound >= GradientBoundPerSegment (within rounding tolerance; strictly >= on ring)
                        double bvh = ExactMeshBoolean.gradient_bound(box, bb);
                        double perSeg = ExactMeshBooleanTestsCrossCarry.GradientBoundPerSegment(box, 0, bb);
                        Assert.True(bvh >= perSeg * (1.0 - 1e-12), $"bvh={bvh} < perSeg={perSeg}");
                    }
                }
            }
        }

        [Fact]
        public void BoundaryBoundBvh_EdgeCases_SmallThresholdOverflowSubnormalNaNAndSumFactor()
        {
            // Threshold: ns <= 4 has no BVH; ns == 5 builds BVH
            for (int ns = 0; ns <= 6; ++ns) {
                var segs = new Vector3d[2 * ns];
                for (int i = 0; i < ns; ++i) {
                    segs[2 * i] = new Vector3d(i * 10, 0, 0);
                    segs[2 * i + 1] = new Vector3d(i * 10 + 5, 1, 0);
                }
                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                if (ns <= ExactMeshBoolean.BoundaryBvhLeafSegments)
                    Assert.Null(bb.NodeCount);
                else
                    Assert.NotNull(bb.NodeCount);
            }

            // Overflowing box diagonal (x from -1e308 to +1e308 -> x1 - x0 = +inf -> NodeDiag[0] = +inf).
            // Query outside root 0 along Y (y = 1e307 so dk >= near while NodeDiag[0] == +inf): must descend
            // rather than accepting +inf * 0.5 <= dk, and stay strictly positive, finite, and conservative.
            {
                var segs = new Vector3d[12];
                for (int i = 0; i < 6; ++i) {
                    double x = i < 3 ? -1e308 : 1e308;
                    segs[2 * i] = new Vector3d(x, i, 0);
                    segs[2 * i + 1] = new Vector3d(x, i + 1, 0);
                }
                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                Assert.NotNull(bb.NodeCount);
                Assert.True(double.IsPositiveInfinity(bb.NodeDiag[0]));
                double[] qBox = { 0.0, 1e307, 0.0, 1.0, 1e307 + 1.0, 1.0 };
                double g = ExactMeshBoolean.gradient_bound(qBox, bb);
                Assert.True(!double.IsNaN(g) && g > 0, $"expected positive bound, got {g}");
                double perSeg = ExactMeshBooleanTestsCrossCarry.GradientBoundPerSegment(qBox, 0, bb);
                Assert.True(g >= perSeg * (1.0 - 1e-12), $"g={g:R} < perSeg={perSeg:R}");
            }

            // Overflowing box_distance (dk == +inf / dt == +inf with finite Lengths and finite Size):
            // Both interior acceptance and leaf evaluation must reject +inf distances and return +infinity
            // instead of passing +inf to far_term_overflow (which would return ~2e-323).
            {
                var segs = new Vector3d[12];
                for (int i = 0; i < 6; ++i) {
                    segs[2 * i] = new Vector3d(-1e308, i * 10.0, 0);
                    segs[2 * i + 1] = new Vector3d(-1e308 + 1e295, i * 10.0 + 10.0, 0);
                }
                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                // Force finite Lengths and Size to simulate a boundary with finite s where box_distance overflows (+1e308 - (-1e308) = +inf).
                for (int i = 0; i < bb.Lengths.Length; ++i) bb.Lengths[i] = 10.0;
                for (int k = 0; k < bb.NodeLen.Length; ++k) bb.NodeLen[k] = 10.0 * bb.NodeCount[k];
                bb.Total = 60.0;
                bb.Size = 1e300;
                // Set Boxes/NodeBoxes x = -1.4e308, box x = +0.55e308 -> 3 * 0.55e308 = 1.65e308 <= MaxValue (finite s, near, slack)
                // while gap = 0.55e308 - (-1.4e308) = 1.95e308 > MaxValue (1.797e308) -> +infinity!
                for (int i = 0; i < 6; ++i) {
                    bb.Boxes[6 * i] = -1.4e308;
                    bb.Boxes[6 * i + 3] = -1.4e308;
                }
                for (int k = 0; k < bb.NodeCount.Length; ++k) {
                    bb.NodeBoxes[6 * k] = -1.4e308;
                    bb.NodeBoxes[6 * k + 3] = -1.4e308;
                    bb.NodeDiag[k] = 100.0; // finite diag so only dk <= double.MaxValue rejects acceptance!
                }
                double[] qInf = { 0.55e308, 0, 0, 0.55e308, 1, 1 };
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.box_distance(qInf, 0, bb.NodeBoxes, 0)));
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.gradient_bound(qInf, bb)),
                    "overflowing dk == +inf with finite s and finite Lengths must return +infinity");
                // Also verify the leaf dt <= double.MaxValue guard (force root descent by setting NodeDiag[0] = +inf):
                bb.NodeDiag[0] = double.PositiveInfinity;
                for (int k = 1; k < bb.NodeCount.Length; ++k)
                    bb.NodeDiag[k] = double.PositiveInfinity;
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.gradient_bound(qInf, bb)),
                    "overflowing leaf dt == +inf with finite s and finite Lengths must return +infinity");
            }

            // Subnormal far_term regime on BVH (ns = 32, d = 2^510, tiny lengths -> subnormal quotients)
            {
                const int ns = 32;
                var segs = new Vector3d[2 * ns];
                double len = Math.Pow(2, -33);
                for (int i = 0; i < ns; ++i) {
                    segs[2 * i] = new Vector3d(i * len, 0, 0);
                    segs[2 * i + 1] = new Vector3d((i + 1) * len, 0, 0);
                }
                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                double D = Math.Pow(2, 510);
                double[] box = { D, 0, 0, D + 1, 1, 1 };
                double bvh = ExactMeshBoolean.gradient_bound(box, bb);
                double s = bb.Size;
                for (int c = 0; c < 6; ++c)
                    s = MathUtil.MaxExact(s, 3 * Math.Abs(box[c]));
                double slack = 1e-12 * s;
                const int Shift = 1120;
                BigInteger exactSum = BigInteger.Zero;
                for (int t = 0; t < ns; ++t) {
                    double dt = ExactMeshBoolean.box_distance(box, 0, bb.Boxes, 6 * t) - slack;
                    exactSum += ExactTermScaled(bb.Lengths[t], dt, Shift);
                }
                Assert.True(DoubleAtLeastScaled(bvh, exactSum, Shift), $"subnormal BVH bound {bvh:R} < exact sum");
                Assert.True(bvh > 0 && bvh < 1e-290);
            }

            // NaN in query box -> +infinity (never finite or NaN)
            {
                var segs = new Vector3d[20];
                for (int i = 0; i < 10; ++i) {
                    segs[2 * i] = new Vector3d(100 * i, 0, 0);
                    segs[2 * i + 1] = new Vector3d(100 * i + 10, 10, 0);
                }
                ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);
                double gNan = ExactMeshBoolean.gradient_bound(new[] { double.NaN, 0, 0, 1, 1, 1 }, bb);
                Assert.True(double.IsPositiveInfinity(gNan), $"NaN query box gave {gNan}");

                // Unusable SumFactor on BVH BoundaryBound -> +infinity
                bb.SumFactor = double.PositiveInfinity;
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.gradient_bound(new[] { 1e5, 1e5, 1e5, 1e5 + 1, 1e5 + 1, 1e5 + 1 }, bb)));
                bb.SumFactor = 0;
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.gradient_bound(new[] { 1e5, 1e5, 1e5, 1e5 + 1, 1e5 + 1, 1e5 + 1 }, bb)));
                bb.SumFactor = double.NaN;
                Assert.True(double.IsPositiveInfinity(ExactMeshBoolean.gradient_bound(new[] { 1e5, 1e5, 1e5, 1e5 + 1, 1e5 + 1, 1e5 + 1 }, bb)));
            }

            // Count-limited BVH node (kills replacing nCount[k] with 1 in far_term):
            // 16 segments of length 4e307 packed into a thin slab along X have finite NodeDiag[0] (~4e307)
            // while NodeLen[0] = 16 * 4e307 overflows to +infinity, so root 0 is accepted at d = 3e307
            // via the count-limited branch count / (2 pi d) = 16 / (2 pi d).
            {
                const int ns = 16;
                var ovSegs = new Vector3d[2 * ns];
                for (int i = 0; i < ns; ++i) {
                    ovSegs[2 * i] = new Vector3d(0, i * 1e300, 0);
                    ovSegs[2 * i + 1] = new Vector3d(4e307, i * 1e300, 0);
                }
                ExactMeshBoolean.BoundaryBound ovBb = ExactMeshBoolean.boundary_bound(ovSegs);
                Assert.True(ovBb.NodeDiag[0] <= double.MaxValue);
                Assert.True(double.IsPositiveInfinity(ovBb.NodeLen[0]));
                double[] qBox = { 0, 3e307, 0, 1e300, 3e307 + 1e300, 1e300 };
                double bvhOv = ExactMeshBoolean.gradient_bound(qBox, ovBb);
                double perSegOv = ExactMeshBooleanTestsCrossCarry.GradientBoundPerSegment(qBox, 0, ovBb);
                Assert.True(!double.IsNaN(bvhOv) && !double.IsInfinity(bvhOv) && bvhOv > 0);
                Assert.True(bvhOv >= perSegOv * (1.0 - 1e-12), $"count-limited overflow node: bvh={bvhOv:R} < perSeg={perSegOv:R}");
            }

            // BoundaryBvhAlpha (0.5) interior-pruning contract & Z-axis split test:
            // Kills mutating BoundaryBvhAlpha = 0.5 -> 100.0 (which would disable all pruning) or -> 0.25,
            // and kills dropping `if (sz > best) { ax = 2; best = sz; }` in build_bb_node.
            {
                const int ns = 16;
                var zSegs = new Vector3d[2 * ns];
                // Interleave Z values and give a small non-zero X span (15 << Z span 1500) so an X-split or
                // index-halving fallback mixes low and high Z on both sides; only a Z-axis split separates them.
                for (int i = 0; i < ns; ++i) {
                    int zi = (i & 1) == 0 ? (i / 2) : (ns - 1 - i / 2);
                    double z = zi * 100.0;
                    double x = (i % 4) * 5.0;
                    zSegs[2 * i] = new Vector3d(x, 0, z);
                    zSegs[2 * i + 1] = new Vector3d(x + 1.0, 1.0, z + 10.0);
                }
                ExactMeshBoolean.BoundaryBound zBb = ExactMeshBoolean.boundary_bound(zSegs);
                Assert.NotNull(zBb.NodeCount);
                int left = zBb.NodeLeft[0], right = zBb.NodeRight[0];
                Assert.True(left >= 0 && right >= 0);
                // Root MUST split along Z (the longest axis, span 1500 vs X span 15, Y span 0)
                Assert.True(zBb.NodeBoxes[6 * left + 5] < zBb.NodeBoxes[6 * right + 2],
                    $"expected root split along Z: left.maxZ={zBb.NodeBoxes[6 * left + 5]}, right.minZ={zBb.NodeBoxes[6 * right + 2]}");

                // Pruning check at BoundaryBvhAlpha = 0.5:
                // Above 0.5 * diag0 (e.g. d = 0.55 * diag0), root 0 MUST be accepted as a single term (exact match to root far_term,
                // strictly larger than the per-segment sum because distant segments along Z are lumped at root's min distance).
                double diag0 = zBb.NodeDiag[0];
                double dAccept = Math.Ceiling(0.55 * diag0);
                double[] qAccept = { 0, 0, -dAccept - 1.0, 1, 1, -dAccept };
                double sA = zBb.Size;
                for (int c = 0; c < 6; ++c) sA = MathUtil.MaxExact(sA, 3 * Math.Abs(qAccept[c]));
                double dkA = ExactMeshBoolean.box_distance(qAccept, 0, zBb.NodeBoxes, 0) - 1e-12 * sA;
                double rootOnly = ExactMeshBoolean.sum_bound(ExactMeshBoolean.far_term(zBb.NodeLen[0], zBb.NodeCount[0], dkA), zBb);
                double bvhAccept = ExactMeshBoolean.gradient_bound(qAccept, zBb);
                double perSegAccept = ExactMeshBooleanTestsCrossCarry.GradientBoundPerSegment(qAccept, 0, zBb);
                Assert.Equal(rootOnly, bvhAccept);
                Assert.True(bvhAccept > perSegAccept * 1.5, $"root acceptance must be distinguishable from leaf scan: bvh={bvhAccept}, perSeg={perSegAccept}");

                // Below 0.5 * diag0 (e.g. d = 0.45 * diag0), root 0 MUST descend (strictly tighter than rootOnly).
                double dDescend = Math.Floor(0.45 * diag0);
                double[] qDescend = { 0, 0, -dDescend - 1.0, 1, 1, -dDescend };
                double sD = zBb.Size;
                for (int c = 0; c < 6; ++c) sD = MathUtil.MaxExact(sD, 3 * Math.Abs(qDescend[c]));
                double dkD = ExactMeshBoolean.box_distance(qDescend, 0, zBb.NodeBoxes, 0) - 1e-12 * sD;
                double rootOnlyD = ExactMeshBoolean.sum_bound(ExactMeshBoolean.far_term(zBb.NodeLen[0], zBb.NodeCount[0], dkD), zBb);
                double bvhDescend = ExactMeshBoolean.gradient_bound(qDescend, zBb);
                Assert.True(bvhDescend < rootOnlyD * 0.9, $"expected descent at 0.45*diag: bvh={bvhDescend}, rootOnly={rootOnlyD}");
            }
        }
    }
}
