using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the normal-range fast BVH filter in AlphaWrapOracle (#2226 Lever A, Option B):
    ///   - direct outer and inner enclosure over #1730's ExactInterval.Down/Up clip and slab bounds
    ///     (O-a note: constant mutants on BoxSlackFactor, BoxInnerSlackFactor, SlabSlackFactor and
    ///     DiscBandSqHalfFactor are killed at helper level here; production call sites are covered by
    ///     the differential, counterexample, 20,000-ulp sweep, high-aspect sliver, and 3-leaf ordering tests below),
    ///   - normal-range guard boundaries and fallback outside [2^-200, 2^200],
    ///   - pinned near-tangent counterexamples (0x3F50624DD2F1D9FD / r = 1e-3 and 0x3fb99999999999d6 / r = 0.1)
    ///     and 20,000-ulp sweeps above r in {1e-2, 1e-3, 1e-4}: fast == forced #1730 bit for bit,
    ///   - differential verification against #1730 on random, near-tangent, slab-band, UTM and extreme-scale queries,
    ///   - MeshAlphaWrap fast vs exact output, NotCleanReason checks, Similarity.All() invariance (exact 2^k frames
    ///     bit-identical to Identity), reuse, and determinism.
    /// </summary>
    public class AlphaWrapOracleFastPathTests
    {
        static List<Vector3d> BuildTestInput(out List<Vector3d> points)
        {
            var rnd = new Random(19);
            var tris = new List<Vector3d>();
            for (int i = 0; i < 12; ++i)
                for (int j = 0; j < 12; ++j) {
                    Vector3d p = new Vector3d(0.1 * i, 0.1 * j, 0.01 * Math.Sin(i + j));
                    Vector3d q = p + new Vector3d(0.1, 0, 0.005 * (rnd.NextDouble() - 0.5));
                    Vector3d w = p + new Vector3d(0, 0.1, 0.005 * (rnd.NextDouble() - 0.5));
                    Vector3d s = p + new Vector3d(0.1, 0.1, 0);
                    tris.Add(p); tris.Add(q); tris.Add(w);
                    tris.Add(q); tris.Add(s); tris.Add(w);
                }
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 0.35, EdgeVertices = 6 }.Generate().MakeDMesh();
            foreach (int tid in sphere.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                sphere.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d o = new Vector3d(0.6, 0.6, 0.45);
                tris.Add(a + o); tris.Add(b + o); tris.Add(c + o);
            }
            // degenerate triangle (segment) and isolated points
            tris.Add(new Vector3d(1.3, 0.2, 0.2)); tris.Add(new Vector3d(1.4, 0.2, 0.2)); tris.Add(new Vector3d(1.5, 0.2, 0.2));
            points = new List<Vector3d> { new Vector3d(1.3, 1.1, 0.15), new Vector3d(0.2, 1.3, 0.05) };
            return tris;
        }

        // FirstEntry with the node boxes tested by the Euclidean distance (rounded, the narrow-passage guard's query with r = alpha): the same
        // value bit for bit as with the boxes grown by r and as without the hierarchy, for hits, misses and segments that touch a vertex ball
        [Theory]
        [InlineData(0, 1.0)]
        [InlineData(1, 1024.0)]
        [InlineData(2, 1.0 / 1024.0)]
        public void FirstEntryRounded_IsBitIdentical(int seed, double scale)
        {
            List<Vector3d> tris = BuildTestInput(out List<Vector3d> points).Select(p => p * scale).ToList();
            points = points.Select(p => p * scale).ToList();
            var oracle = new AlphaWrapOracle(tris, points);
            var rnd = new Random(seed);
            Vector3d Rand(double s) { return scale * s * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1); }
            Vector3d center = scale * new Vector3d(0.6, 0.6, 0.2);
            int hits = 0, misses = 0;
            for (int q = 0; q < 6000; ++q) {
                double r = scale * (q % 3 == 0 ? 0.02 : q % 3 == 1 ? 0.2 : 0.5);
                Vector3d a = center + Rand(1.5), b = a + Rand(q % 2 == 0 ? 0.3 : 2);
                if (q % 5 < 2) {
                    // tangent: a segment whose middle is at r (or a few parts in 1e15 off) from an input vertex, across the direction to it
                    Vector3d v = q % 5 == 0 ? points[rnd.Next(points.Count)] : tris[rnd.Next(tris.Count)];
                    Vector3d n = Rand(1).Normalized, u = n.UnitCross(Rand(1));
                    Vector3d m = v + r * (1 + (rnd.Next(9) - 4) * 1e-15) * n;
                    a = m - scale * rnd.NextDouble() * u;
                    b = m + scale * rnd.NextDouble() * u;
                }
                double plain = oracle.FirstEntry(a, b, r), rounded = oracle.FirstEntry(a, b, r, true);
                Assert.True(BitConverter.DoubleToInt64Bits(plain) == BitConverter.DoubleToInt64Bits(rounded), $"query {q}: {plain:R} {rounded:R}");
                Assert.True(plain >= 0 == oracle.ComesWithin(a, b, r), $"query {q}: {plain:R}");
                if (plain >= 0) hits++; else misses++;
            }
            Assert.True(hits > 500 && misses > 500, hits + " " + misses);
        }

        // a hit at exactly r from the corner of a box: the rounded box must not lose it
        [Theory]
        [InlineData(3, 4, 0, 5)]
        [InlineData(2, 3, 6, 7)]
        [InlineData(8, 4, 1, 9)]
        public void FirstEntryRounded_KeepsATouchOfTheCorner(double x, double y, double z, double r)
        {
            // (the origin is the upper corner of its box, the other points lie behind it)
            var oracle = new AlphaWrapOracle(new List<Vector3d>(), Enumerable.Range(0, 200).Select(k => -k * new Vector3d(100, 90, 80)).ToList());
            var a = new Vector3d(x, y, z);
            foreach (double s in new[] { 1, 1024, 1.0 / 1024 }) {
                Vector3d away = s * 3 * a;
                double plain = oracle.FirstEntry(away, s * a, s * r);
                Assert.True(plain >= 0);
                Assert.Equal(plain, oracle.FirstEntry(away, s * a, s * r, true));
                Assert.True(oracle.ComesWithin(away, s * a, s * r));
            }
        }

        // IsCloserThan: the comparison of DistanceSquared, also at the distance itself and one unit in the last place above it
        [Theory]
        [InlineData(1.0)]
        [InlineData(1024.0)]
        public void IsCloserThan_IsTheComparisonOfTheDistance(double scale)
        {
            List<Vector3d> tris = BuildTestInput(out List<Vector3d> points).Select(p => p * scale).ToList();
            var oracle = new AlphaWrapOracle(tris, points.Select(p => p * scale).ToList());
            var rnd = new Random(3);
            int closer = 0, not = 0;
            for (int q = 0; q < 4000; ++q) {
                Vector3d p = scale * new Vector3d(3 * rnd.NextDouble() - 1, 3 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1);
                double d2 = oracle.DistanceSquared(p, out _), d = Math.Sqrt(d2);
                foreach (double r in new[] { d, d * (1 + MathUtil.Epsilon), d * (1 - MathUtil.Epsilon), 0.5 * d, 2 * d, 0.3 * scale }) {
                    bool got = oracle.IsCloserThan(p, r);
                    Assert.Equal(d2 < r * r, got);
                    if (got) closer++; else not++;
                }
            }
            Assert.True(closer > 1000 && not > 1000);
            Assert.False(new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d>()).IsCloserThan(Vector3d.Zero, 1));
        }

        // Direct outer enclosure test: for every normal-range interval in [0, 1], clip_fast strictly encloses #1730's
        // ExactInterval.Down/Up clip (both dir > 0, dir < 0, and dir == 0). The adversarial M ~ 1, t ~ 1 corner
        // kills narrowing BoxSlackFactor (32 -> 8 or 32 -> 6 violates tb_fast >= tb_1730).
        [Fact]
        public void ClipFast_StrictlyEnclosesExactIntervalClip()
        {
            double eps = MathUtil.Epsilon;
            var rnd = new Random(7);

            // 1. Adversarial corner near M = 1 + k*eps, d = 2*M, t = 1 - dt*eps (tightest enclosure margin vs #1730)
            int adversarialChecked = 0;
            foreach (double baseM in new[] { 1.0, 1.0 + 3 * eps, 1.0001, 1.25, 1.5, 1.9999 }) {
                for (int dk = 0; dk < 64; ++dk) {
                    double M = baseM + dk * eps;
                    double a = -M, b = M, d = b - a;
                    foreach (double rFrac in new[] { 0.0, 0.25, 0.5, 0.75, 1.0 }) {
                        double r = M * rFrac;
                        for (int dt = 1; dt <= 16; ++dt) {
                            double t = 1.0 - dt * eps;
                            double mx = (a + t * d) - r;
                            if (Math.Abs(mx) <= M) {
                                double mn = Math.Max(-M, mx - 0.1 * M);
                                double qMax = Math.Max(Math.Max(Math.Abs(mn), Math.Abs(mx)), Math.Max(M, r));
                                double e0 = 0, e1 = 1, f0 = 0, f1 = 1;
                                bool eOk = AlphaWrapOracle.ClipExactForTests(mn, mx, r, a, d, ref e0, ref e1);
                                bool fOk = AlphaWrapOracle.ClipFastForTests(mn, mx, r, qMax, a, d, ref f0, ref f1);
                                if (eOk) {
                                    Assert.True(fOk, $"fast missed exact hit: M={M:R}, r={r:R}, mx={mx:R}");
                                    Assert.True(f0 <= e0, $"f0={f0:R} > e0={e0:R}");
                                    Assert.True(f1 >= e1, $"f1={f1:R} < e1={e1:R} (M={M:R}, r={r:R}, mx={mx:R})");
                                    adversarialChecked++;
                                }
                                // Mirrored negative direction
                                e0 = 0; e1 = 1; f0 = 0; f1 = 1;
                                eOk = AlphaWrapOracle.ClipExactForTests(-mx, -mn, r, -a, -d, ref e0, ref e1);
                                fOk = AlphaWrapOracle.ClipFastForTests(-mx, -mn, r, qMax, -a, -d, ref f0, ref f1);
                                if (eOk) {
                                    Assert.True(fOk);
                                    Assert.True(f0 <= e0);
                                    Assert.True(f1 >= e1);
                                }
                            }
                        }
                    }
                }
            }
            Assert.True(adversarialChecked > 5000, adversarialChecked.ToString());

            // 2. Random scales across [2^-180, 2^180], positive / negative / zero directions
            int randomHits = 0;
            for (int k = 0; k < 20000; ++k) {
                double scale = ExactPoint3.ScaleB(1.0, rnd.Next(-180, 181));
                double a = (2 * rnd.NextDouble() - 1) * scale;
                double b = k % 20 == 0 ? a : (2 * rnd.NextDouble() - 1) * scale;
                double d = b - a;
                if (d != 0 && (Math.Abs(d) < ExactPoint3.ScaleB(1.0, -200) || Math.Abs(d) > ExactPoint3.ScaleB(1.0, 200)))
                    continue;
                double u = (2 * rnd.NextDouble() - 1) * scale;
                double v = (2 * rnd.NextDouble() - 1) * scale;
                double mn = Math.Min(u, v), mx = Math.Max(u, v);
                double r = k % 5 == 0 ? 0.0 : rnd.NextDouble() * scale;
                double qMax = Math.Max(Math.Max(Math.Abs(mn), Math.Abs(mx)), Math.Max(Math.Max(Math.Abs(a), Math.Abs(b)), r));
                if (qMax < ExactPoint3.ScaleB(1.0, -200) || qMax > ExactPoint3.ScaleB(1.0, 200))
                    continue;
                double tmax = k % 3 == 0 ? 1.0 : rnd.NextDouble();
                double e0 = 0, e1 = tmax, f0 = 0, f1 = tmax;
                bool eOk = AlphaWrapOracle.ClipExactForTests(mn, mx, r, a, d, ref e0, ref e1);
                bool fOk = AlphaWrapOracle.ClipFastForTests(mn, mx, r, qMax, a, d, ref f0, ref f1);
                if (eOk) {
                    Assert.True(fOk, $"fast missed exact clip at k={k}");
                    Assert.True(f0 <= e0, $"f0={f0:R} > e0={e0:R} at k={k}");
                    Assert.True(f1 >= e1, $"f1={f1:R} < e1={e1:R} at k={k}");
                    randomHits++;
                }
            }
            Assert.True(randomHits > 5000, randomHits.ToString());
        }

        // Direct inner enclosure test: whenever ClipInnerForTests accepts [i0, i1], #1730's ExactInterval clip
        // must accept [e0, e1] with e0 <= i0 and e1 >= i1. Narrowing BoxInnerSlackFactor (16 -> 0 or 16 -> 2) violates this.
        [Fact]
        public void ClipInner_StrictlyEnclosedByExactIntervalClip()
        {
            double eps = MathUtil.Epsilon;
            var rnd = new Random(11);

            // 1. Adversarial corner near M = 1 + k*eps, d = 2*M, t = 1 - dt*eps
            int adversarialChecked = 0;
            foreach (double baseM in new[] { 1.0, 1.0 + 3 * eps, 1.0001, 1.5, 1.9999 }) {
                for (int dk = 0; dk < 64; ++dk) {
                    double M = baseM + dk * eps;
                    double a = -M, b = M, d = b - a;
                    foreach (double rFrac in new[] { 0.0, 0.25, 0.5, 1.0 }) {
                        double r = M * rFrac;
                        for (int dt = 1; dt <= 16; ++dt) {
                            double t = 1.0 - dt * eps;
                            double mx = (a + t * d) - r;
                            if (Math.Abs(mx) <= M) {
                                double mn = Math.Max(-M, mx - 0.1 * M);
                                double qMax = Math.Max(Math.Max(Math.Abs(mn), Math.Abs(mx)), Math.Max(M, r));
                                double e0 = 0, e1 = 1, i0 = 0, i1 = 1;
                                bool iOk = AlphaWrapOracle.ClipInnerForTests(mn, mx, r, qMax, a, d, ref i0, ref i1);
                                bool eOk = AlphaWrapOracle.ClipExactForTests(mn, mx, r, a, d, ref e0, ref e1);
                                if (iOk) {
                                    Assert.True(eOk, $"inner accepted where exact missed: M={M:R}, r={r:R}, mx={mx:R}");
                                    Assert.True(e0 <= i0, $"e0={e0:R} > i0={i0:R}");
                                    Assert.True(e1 >= i1, $"e1={e1:R} < i1={i1:R}");
                                    adversarialChecked++;
                                }
                                // Mirrored negative direction
                                e0 = 0; e1 = 1; i0 = 0; i1 = 1;
                                iOk = AlphaWrapOracle.ClipInnerForTests(-mx, -mn, r, qMax, -a, -d, ref i0, ref i1);
                                eOk = AlphaWrapOracle.ClipExactForTests(-mx, -mn, r, -a, -d, ref e0, ref e1);
                                if (iOk) {
                                    Assert.True(eOk);
                                    Assert.True(e0 <= i0);
                                    Assert.True(e1 >= i1);
                                }
                            }
                        }
                    }
                }
            }
            Assert.True(adversarialChecked > 3000, adversarialChecked.ToString());

            // 2. Point box with r = 0 (rInner < 0 => mnIn > mxIn) must reject (trigger fallback)
            double p0 = 0, p1 = 1;
            Assert.False(AlphaWrapOracle.ClipInnerForTests(0, 0, 0, 1.0, -1, 2, ref p0, ref p1));
            Assert.False(AlphaWrapOracle.ClipInnerForTests(0, 0, 0, 1.0, 0, 0, ref p0, ref p1));

            // 3. Random scales across [2^-180, 2^180], positive / negative / zero directions
            int randomInnerHits = 0;
            for (int k = 0; k < 20000; ++k) {
                double scale = ExactPoint3.ScaleB(1.0, rnd.Next(-180, 181));
                double a = (2 * rnd.NextDouble() - 1) * scale;
                double b = k % 20 == 0 ? a : (2 * rnd.NextDouble() - 1) * scale;
                double d = b - a;
                if (d != 0 && (Math.Abs(d) < ExactPoint3.ScaleB(1.0, -200) || Math.Abs(d) > ExactPoint3.ScaleB(1.0, 200)))
                    continue;
                double u = (2 * rnd.NextDouble() - 1) * scale;
                double v = (2 * rnd.NextDouble() - 1) * scale;
                double mn = Math.Min(u, v), mx = Math.Max(u, v);
                double r = k % 5 == 0 ? 0.0 : rnd.NextDouble() * scale;
                double qMax = Math.Max(Math.Max(Math.Abs(mn), Math.Abs(mx)), Math.Max(Math.Max(Math.Abs(a), Math.Abs(b)), r));
                if (qMax < ExactPoint3.ScaleB(1.0, -200) || qMax > ExactPoint3.ScaleB(1.0, 200))
                    continue;
                double tmax = k % 3 == 0 ? 1.0 : rnd.NextDouble();
                double e0 = 0, e1 = tmax, i0 = 0, i1 = tmax;
                bool iOk = AlphaWrapOracle.ClipInnerForTests(mn, mx, r, qMax, a, d, ref i0, ref i1);
                bool eOk = AlphaWrapOracle.ClipExactForTests(mn, mx, r, a, d, ref e0, ref e1);
                if (iOk) {
                    Assert.True(eOk, $"inner accepted where exact missed at k={k}");
                    Assert.True(e0 <= i0, $"e0={e0:R} > i0={i0:R} at k={k}");
                    Assert.True(e1 >= i1, $"e1={e1:R} < i1={i1:R} at k={k}");
                    randomInnerHits++;
                }
            }
            Assert.True(randomInnerHits > 5000, randomInnerHits.ToString());
        }

        // Direct slab enclosure test: fast slab interval [dMin - slabMargin, dMax + slabMargin] strictly encloses
        // #1730's ExactInterval.Down/Up slab bound. The nodeMax = queryMax = qMax boundary kills halving SlabSlackFactor (256 -> 128).
        [Fact]
        public void SlabFast_StrictlyEnclosesExactIntervalSlab()
        {
            var rnd = new Random(13);
            for (int k = 0; k < 5000; ++k) {
                double qMax = ExactPoint3.ScaleB(1.0 + rnd.NextDouble(), rnd.Next(-180, 181));
                double nodeMax = k % 2 == 0 ? qMax : rnd.NextDouble() * qMax;
                double queryMax = k % 2 == 0 ? qMax : rnd.NextDouble() * qMax;
                double r = k % 4 == 0 ? qMax : rnd.NextDouble() * qMax;
                double dMin = -1.7 * nodeMax * rnd.NextDouble();
                double dMax = 1.7 * nodeMax * rnd.NextDouble();
                if (dMin > dMax) { double t = dMin; dMin = dMax; dMax = t; }
                AlphaWrapOracle.SlabBoundsForTests(dMin, dMax, r, nodeMax, queryMax, qMax,
                    out double fastLo, out double fastHi, out double exactLo, out double exactHi);
                Assert.True(fastLo <= exactLo, $"fastLo={fastLo:R} > exactLo={exactLo:R} at k={k}");
                Assert.True(fastHi >= exactHi, $"fastHi={fastHi:R} < exactHi={exactHi:R} at k={k}");
            }
        }

        // Normal-range guard boundaries: normal inputs take the fast path, extreme / degenerate / invalid inputs fall back to #1730.
        [Fact]
        public void RangeGuard_MatchesNormalEnvelopeAndFallsBackOutside()
        {
            var normal = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(1, 0, 0) });
            Assert.True(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(2, 0, 0), 0.1));
            Assert.True(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(2, 0, 0), 0.0));
            Assert.True(normal.UsesFastFirstEntry(new Vector3d(1, 0, 0), new Vector3d(1, 0, 0), 0.0));
            Assert.True(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.1));
            Assert.True(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.0));

            // Inclusive envelope boundaries (2^-200 and 2^200) must take the fast path
            double atLo = ExactPoint3.ScaleB(1.0, -200);
            double atHi = ExactPoint3.ScaleB(1.0, 200);
            var loOracle = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(atLo, 0, 0) });
            Assert.True(loOracle.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(atLo, atLo, atLo), atLo));
            Assert.True(loOracle.UsesFastTetrahedron(Vector3d.Zero, new Vector3d(atLo, 0, 0), new Vector3d(0, atLo, 0), new Vector3d(0, 0, atLo), atLo));
            var hiOracle = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(atHi, 0, 0) });
            Assert.True(hiOracle.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(atHi, atHi, atHi), atHi));
            Assert.True(hiOracle.UsesFastTetrahedron(Vector3d.Zero, new Vector3d(atHi, 0, 0), new Vector3d(0, atHi, 0), new Vector3d(0, 0, atHi), atHi));

            // Isolate |d_k| > 2^200 while qMax == 2^200 (a = -2^200, b = +2^200 => d.x = 2^201)
            Assert.False(hiOracle.UsesFastFirstEntry(new Vector3d(-atHi, 0, 0), new Vector3d(atHi, 0, 0), 0.0));
            // Subnormal direction falls back
            double sub = ExactPoint3.ScaleB(1.0, -1026);
            Assert.False(normal.UsesFastFirstEntry(new Vector3d(-1, -sub, 0), new Vector3d(1, sub, 0), 0));
            // Direction just below 2^-200 falls back on every axis (x, y, z)
            double belowLo = ExactPoint3.ScaleB(1.0, -201);
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(belowLo, 1, 0), 0.1));
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(1, belowLo, 0), 0.1));
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(1, 0, belowLo), 0.1));
            // Negative tree coordinate beyond -2^200 (nd[0].Min.MaxAbs > 2^200, nd[0].Max.MaxAbs == 0) falls back for O(1) query
            double aboveHi = ExactPoint3.ScaleB(1.0, 201);
            var negHugeOracle = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(-aboveHi, 0, 0), Vector3d.Zero });
            Assert.False(negHugeOracle.UsesFastFirstEntry(Vector3d.Zero, Vector3d.AxisX, 0.1));
            Assert.False(negHugeOracle.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.1));
            // Coordinate above 2^200 falls back
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(aboveHi, 0, 0), 0.1));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, new Vector3d(aboveHi, 0, 0), Vector3d.AxisY, Vector3d.AxisZ, 0.1));
            // Huge / tiny / negative / NaN radius or margin falls back
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, Vector3d.AxisX, aboveHi));
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, Vector3d.AxisX, ExactPoint3.ScaleB(1.0, -250)));
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, Vector3d.AxisX, -1e-3));
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, Vector3d.AxisX, double.NaN));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, ExactPoint3.ScaleB(1.0, -250)));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, ExactPoint3.ScaleB(1.0, 250)));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, -1e-3));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, double.NaN));
            // All-zero input (qMax == 0) falls back
            var zero = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero });
            Assert.False(zero.UsesFastFirstEntry(Vector3d.Zero, Vector3d.Zero, 0));
            Assert.False(zero.UsesFastTetrahedron(Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 0));
            // Tiny tree & query (< 2^-200) falls back
            var tiny = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(belowLo, 0, 0) });
            Assert.False(tiny.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(belowLo, 0, 0), 0));
            Assert.False(tiny.UsesFastTetrahedron(Vector3d.Zero, new Vector3d(belowLo, 0, 0), new Vector3d(0, belowLo, 0), new Vector3d(0, 0, belowLo), belowLo));
            // ForceExactPathForTests disables fast path
            normal.ForceExactPathForTests = true;
            Assert.False(normal.UsesFastFirstEntry(Vector3d.Zero, new Vector3d(2, 0, 0), 0.1));
            Assert.False(normal.UsesFastTetrahedron(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.1));
        }

        // Differential test: fast path vs #1730 exact path on random, near-tangent, grazing, UTM, and axis-aligned queries.
        [Fact]
        public void Differential_FirstEntryAndTetrahedronTouches_MatchExactPath()
        {
            var tris = BuildTestInput(out var points);
            var fastOracle = new AlphaWrapOracle(tris, points) { CountStatsForTests = true };
            var exactOracle = new AlphaWrapOracle(tris, points) { ForceExactPathForTests = true };

            var rnd = new Random(23);
            int entryHits = 0, entryMisses = 0, fastEntryCount = 0;
            for (int k = 0; k < 4000; ++k) {
                double r = k % 10 == 0 ? 0.0 : (k % 3 == 0 ? 1e-4 : 0.002 + 0.05 * rnd.NextDouble());
                Vector3d a = new Vector3d(1.6 * rnd.NextDouble() - 0.1, 1.6 * rnd.NextDouble() - 0.1, 1.0 * rnd.NextDouble() - 0.1);
                Vector3d b;
                if (k % 5 == 0) {
                    // axis-aligned (exercises dir == 0 branch)
                    b = a + new Vector3d(0, 0, -0.5);
                } else if (k % 4 == 0) {
                    // near-tangent grazing the z ~ 0 patch
                    a.z = r * (0.5 + rnd.NextDouble());
                    b = a + new Vector3d(0.4 * (rnd.NextDouble() - 0.5), 0.4 * (rnd.NextDouble() - 0.5), r * (rnd.NextDouble() - 0.7));
                } else {
                    b = a + 0.6 * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                }
                if (fastOracle.UsesFastFirstEntry(a, b, r)) fastEntryCount++;
                double tf = fastOracle.FirstEntry(a, b, r);
                double te = exactOracle.FirstEntry(a, b, r);
                Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                Assert.Equal(BitConverter.DoubleToInt64Bits(fastOracle.FirstEntryBruteForce(a, b, r)), BitConverter.DoubleToInt64Bits(tf));
                if (tf >= 0) entryHits++; else entryMisses++;
            }
            Assert.True(fastEntryCount == 4000, $"expected all 4000 normal queries on fast path, got {fastEntryCount}");
            Assert.True(entryHits > 500 && entryMisses > 500, $"{entryHits} hits, {entryMisses} misses");
            // Bound fallback and Stage-2 ancestor-check rates so a broken fast path cannot silently hide behind fallback
            Assert.Equal(4000, fastOracle.FastEntryCalls);
            Assert.Equal(0, fastOracle.FastEntryFallbacks);
            Assert.True(fastOracle.FastEntryAncestorChecks < 400, $"unexpected Stage-2 rate: {fastOracle.FastEntryAncestorChecks}/4000");

            int touches = 0, apart = 0, fastTetCount = 0;
            foreach (double margin in new[] { 0.0, 1e-6, 1e-3, 0.03 }) {
                for (int k = 0; k < 1000; ++k) {
                    Vector3d c = new Vector3d(1.6 * rnd.NextDouble() - 0.1, 1.6 * rnd.NextDouble() - 0.1, 1.0 * rnd.NextDouble() - 0.1);
                    double s = 0.02 + 0.25 * rnd.NextDouble();
                    Vector3d v0 = c;
                    Vector3d v1 = c + s * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    Vector3d v2 = c + s * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    // Include degenerate-face tets (v3 == v2) to exercise FastGap2Ok == false inside tet_rec_fast
                    Vector3d v3 = k % 25 == 0 ? v2 : c + s * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    if (fastOracle.UsesFastTetrahedron(v0, v1, v2, v3, margin)) fastTetCount++;
                    bool bf = fastOracle.TetrahedronTouches(v0, v1, v2, v3, margin);
                    bool be = exactOracle.TetrahedronTouches(v0, v1, v2, v3, margin);
                    Assert.Equal(be, bf);
                    if (bf) touches++; else apart++;
                }
            }
            Assert.True(fastTetCount == 4000, $"expected all 4000 normal tets on fast path, got {fastTetCount}");
            Assert.True(touches > 300 && apart > 300, $"{touches} touches, {apart} apart");
            Assert.Equal(4000, fastOracle.FastTetCalls);
            Assert.Equal(0, fastOracle.FastTetFallbacks);
        }

        // Differential test on extreme scales outside [2^-200, 2^200] and UTM boundary cases.
        [Fact]
        public void Differential_ExtremeScalesAndUtm_MatchExactPath()
        {
            // 1. Subnormal direction (2^-1026) — both mixed-scale and pure-subnormal (pure-subnormal also kills M3a via FirstEntry value)
            {
                double h = ExactPoint3.ScaleB(1.0, -1026);
                var o = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero });
                var e = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { ForceExactPathForTests = true };
                Vector3d a = new Vector3d(-1, -h, 0), b = new Vector3d(1, h, 0);
                Assert.False(o.UsesFastFirstEntry(a, b, 0));
                Assert.Equal(e.FirstEntry(a, b, 0), o.FirstEntry(a, b, 0));
                Assert.Equal(0.5, o.FirstEntry(a, b, 0));
                Vector3d aSub = new Vector3d(-h, -h, 0), bSub = new Vector3d(h, h, 0);
                Assert.False(o.UsesFastFirstEntry(aSub, bSub, 0));
                Assert.Equal(e.FirstEntry(aSub, bSub, 0), o.FirstEntry(aSub, bSub, 0));
                Assert.Equal(0.0, o.FirstEntry(aSub, bSub, 0));
            }
            // 2. Huge coordinates (2^250) and tiny coordinates (2^-250)
            foreach (int exp in new[] { -250, 250 }) {
                double s = ExactPoint3.ScaleB(1.0, exp);
                var pts = new List<Vector3d> { new Vector3d(s, 0, 0), new Vector3d(0, s, 0), new Vector3d(0, 0, s) };
                var o = new AlphaWrapOracle(new List<Vector3d>(), pts);
                var e = new AlphaWrapOracle(new List<Vector3d>(), pts) { ForceExactPathForTests = true };
                Vector3d a = new Vector3d(-s, 0, 0), b = new Vector3d(2 * s, 0, 0);
                Assert.False(o.UsesFastFirstEntry(a, b, 0.1 * s));
                Assert.Equal(e.FirstEntry(a, b, 0.1 * s), o.FirstEntry(a, b, 0.1 * s));
                Assert.False(o.UsesFastTetrahedron(Vector3d.Zero, new Vector3d(s, 0, 0), new Vector3d(0, s, 0), new Vector3d(0, 0, s), 0.1 * s));
                Assert.Equal(
                    e.TetrahedronTouches(Vector3d.Zero, new Vector3d(s, 0, 0), new Vector3d(0, s, 0), new Vector3d(0, 0, s), 0.1 * s),
                    o.TetrahedronTouches(Vector3d.Zero, new Vector3d(s, 0, 0), new Vector3d(0, s, 0), new Vector3d(0, 0, s), 0.1 * s));
            }
            // 3. Tiny margin at 2^126 scale & huge margin at 2^-126 scale (must fall back and match exact)
            {
                double sBig = ExactPoint3.ScaleB(1.0, 126), mTiny = ExactPoint3.ScaleB(1.0, -600);
                var o = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * mTiny) });
                var e = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * mTiny) }) { ForceExactPathForTests = true };
                Vector3d a = Vector3d.Zero, b = new Vector3d(sBig, 0, 0), c = new Vector3d(0, sBig, 0), d = new Vector3d(0, 0, sBig);
                Assert.False(o.UsesFastTetrahedron(a, b, c, d, mTiny));
                Assert.Equal(e.TetrahedronTouches(a, b, c, d, mTiny), o.TetrahedronTouches(a, b, c, d, mTiny));
                Assert.True(o.TetrahedronTouches(a, b, c, d, mTiny));
            }
            // 3b. Non-degenerate normal-range tets where m2 * l2 overflows (> double.MaxValue) or underflows (< MinNormal),
            // exercising FastGap2Ok == false inside tet_rec_fast (must delegate to face_separates so pruning still fires
            // and answers match exact path; kills FastGap2Ok = true mutant where gap*gap > +Inf never prunes)
            {
                double s = ExactPoint3.ScaleB(1.0, 190);
                double m = ExactPoint3.ScaleB(1.0, 180); // l2 ~ 2^760, m2 ~ 2^360 => m2 * l2 overflows to +Inf
                // Place far inside per-axis margin box [0, s+m]^3 so AABB/slab pass and slanted face N0 = (s^2, s^2, s^2) prunes
                Vector3d a = Vector3d.Zero, b = new Vector3d(s, 0, 0), c = new Vector3d(0, s, 0), d = new Vector3d(0, 0, s);
                var near = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * m) });
                var nearE = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * m) }) { ForceExactPathForTests = true };
                var far = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0.6 * s, 0.6 * s, 0.6 * s) });
                var farE = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0.6 * s, 0.6 * s, 0.6 * s) }) { ForceExactPathForTests = true };
                Assert.True(near.UsesFastTetrahedron(a, b, c, d, m));
                Assert.Equal(nearE.TetrahedronTouches(a, b, c, d, m), near.TetrahedronTouches(a, b, c, d, m));
                Assert.False(far.TetrahedronTouches(a, b, c, d, m, out int farTests));
                Assert.False(farE.TetrahedronTouches(a, b, c, d, m, out int farExactTests));
                Assert.Equal(0, farExactTests);
                Assert.Equal(0, farTests);
            }
            {
                // l2 ~ 2^-720, m2 ~ 2^-380 => m2 * l2 ~ 2^-1100 underflows to 0 inside [2^-200, 2^200]
                double s2 = ExactPoint3.ScaleB(1.0, -180), m2 = ExactPoint3.ScaleB(1.0, -190);
                var near = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * m2) });
                var nearE = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -0.5 * m2) }) { ForceExactPathForTests = true };
                var far = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -2.0 * m2) });
                var farE = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0, 0, -2.0 * m2) }) { ForceExactPathForTests = true };
                Vector3d a = Vector3d.Zero, b = new Vector3d(s2, 0, 0), c = new Vector3d(0, s2, 0), d = new Vector3d(0, 0, s2);
                Assert.True(near.UsesFastTetrahedron(a, b, c, d, m2));
                Assert.Equal(nearE.TetrahedronTouches(a, b, c, d, m2), near.TetrahedronTouches(a, b, c, d, m2));
                Assert.Equal(farE.TetrahedronTouches(a, b, c, d, m2), far.TetrahedronTouches(a, b, c, d, m2));
            }
            // 4. UTM small radius & opposite rounding (on fast path, must match exact bit-for-bit)
            {
                double y0 = 5712043.5, ulp = ExactPoint3.ScaleB(1.0, -30), r = 1.4 * ulp;
                var o = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0.5, y0, 0) });
                var e = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { new Vector3d(0.5, y0, 0) }) { ForceExactPathForTests = true };
                Vector3d a = new Vector3d(-1, y0 - 2 * ulp, 0), b = new Vector3d(1, y0 - ulp, 0);
                Assert.True(o.UsesFastFirstEntry(a, b, r));
                Assert.Equal(BitConverter.DoubleToInt64Bits(e.FirstEntry(a, b, r)), BitConverter.DoubleToInt64Bits(o.FirstEntry(a, b, r)));
            }
            {
                Vector3d p = new Vector3d(2.9800848651405232e-12, 3.265311463278164e-12, 0.0);
                double r = 6.881275750678796e-29;
                Vector3d a = new Vector3d(-752.9165473261443, -833.5095509181443, 0.0);
                Vector3d b = new Vector3d(902.686155529702, 999.3106603747793, 0.0);
                var o = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { p });
                var e = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { p }) { ForceExactPathForTests = true };
                Assert.True(o.UsesFastFirstEntry(a, b, r));
                Assert.Equal(BitConverter.DoubleToInt64Bits(e.FirstEntry(a, b, r)), BitConverter.DoubleToInt64Bits(o.FirstEntry(a, b, r)));
            }
        }

        // Pinned near-tangent counterexamples: sphere_entry's discriminant cancellation reports a hit outside r,
        // #1730's box clip prunes the node (-1), and Option B's inner-band test detects the near-tangent hit and
        // falls back to #1730 so fast == forced exact bit for bit.
        [Fact]
        public void FirstEntry_NearTangentCounterexamples_MatchExactBitForBit()
        {
            // 1. Coordinator counterexample from #2340 review: x = 0x3F50624DD2F1D9FD (~1e-3 + 4.9e-14), r = 1e-3
            {
                double x = BitConverter.Int64BitsToDouble(0x3F50624DD2F1D9FDL);
                double r = 1e-3;
                Vector3d a = new Vector3d(x, -1.0, 0.0);
                Vector3d b = new Vector3d(x, 1.0, 0.0);
                var fast = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { CountStatsForTests = true };
                var exact = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { ForceExactPathForTests = true };

                Assert.True(fast.UsesFastFirstEntry(a, b, r));
                double brute = fast.FirstEntryBruteForce(a, b, r);
                Assert.True(brute >= 0, $"expected brute-force discriminant hit, got {brute}");
                double tf = fast.FirstEntry(a, b, r);
                double te = exact.FirstEntry(a, b, r);
                Assert.Equal(-1.0, te);
                Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                Assert.Equal(1, fast.FastEntryFallbacks);
            }
            // 2. N1 near-tangent counterexample: x = 0x3fb99999999999d6 (~0.1 + 8.327e-16), r = 0.1
            {
                double x = BitConverter.Int64BitsToDouble(0x3fb99999999999d6L);
                double r = 0.1;
                Vector3d a = new Vector3d(x, -0.9, 0.0);
                Vector3d b = new Vector3d(x, 0.9, 0.0);
                var fast = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { CountStatsForTests = true };
                var exact = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { ForceExactPathForTests = true };

                Assert.True(fast.UsesFastFirstEntry(a, b, r));
                Assert.Equal(0.5, fast.FirstEntryBruteForce(a, b, r));
                double tf = fast.FirstEntry(a, b, r);
                double te = exact.FirstEntry(a, b, r);
                Assert.Equal(-1.0, te);
                Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                Assert.Equal(1, fast.FastEntryFallbacks);
            }
            // 3. Tilted-plane slab-band counterexample: AABB is [-1, 1]^2 x [0, 1] so box_entry_inner passes with huge
            //    margin, while the diagonal slab N = (1, 1, 0)/sqrt(2), DMin = DMax = 0 prunes in #1730 (slack ~2.84e-14)
            //    and sphere_entry at (0, 0, 0) hits via discriminant overshoot (~4.9e-14). Kills dropping the inner slab check in win_path_certain.
            {
                var tris = new List<Vector3d> {
                    new Vector3d(-1, 1, 0), new Vector3d(1, -1, 0), new Vector3d(1, -1, 1),
                    new Vector3d(-1, 1, 0), new Vector3d(1, -1, 1), new Vector3d(-1, 1, 1),
                };
                var pts = new List<Vector3d> { Vector3d.Zero };
                var fast = new AlphaWrapOracle(tris, pts) { CountStatsForTests = true };
                var exact = new AlphaWrapOracle(tris, pts) { ForceExactPathForTests = true };
                double r = 1e-3;
                Vector3d n = new Vector3d(1, 1, 0).Normalized;
                Vector3d tDir = new Vector3d(1, -1, 0).Normalized;
                int slabCatchCount = 0;
                // Sweep h across [r + 2e-14, r + 6e-14] on both sides (+n and -n) of the tilted plane so both
                // DMax and DMin slab checks in Stage 1 and Stage 2 are exercised.
                foreach (double sign in new[] { 1.0, -1.0 }) {
                    for (int k = 0; k <= 400; ++k) {
                        double h = sign * (r + (2.0e-14 + k * 1.0e-16));
                        Vector3d a = h * n - tDir;
                        Vector3d b = h * n + tDir;
                        double tf = fast.FirstEntry(a, b, r);
                        double te = exact.FirstEntry(a, b, r);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                        if (te < 0 && fast.FirstEntryBruteForce(a, b, r) >= 0) slabCatchCount++;
                    }
                }
                Assert.True(slabCatchCount > 0, "expected tilted-slab overshoot cases where #1730 prunes via slab");
                Assert.True(fast.FastEntryFallbacks > 0);
            }
        }

        // Stage-2 slab-check killer (#2340 N1): triangle 328 of Sphere3Generator_NormalizedCube(Radius=1, EdgeVertices=8)
        // at both 2^150 and unscaled 2^0 (by 2^k invariance), plus negated vertices/segment for the mirrored DMin side.
        // The segment runs parallel to the triangle plane at distance r + 6.196e-13 (brute-force discriminant hit at
        // 0.40851770980119523): Stage 1 rejects, Stage 2's box_entry passes, and only Stage 2's exact slab check rejects
        // so fast falls back to #1730 (-1). Dropping either half of the slab check in win_path_exact_reachable returns 0.40851770980119523.
        [Fact]
        public void FirstEntry_Stage2SlabCheck_MatchesExactAndKillsSlabDropMutant()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 8 }.Generate().MakeDMesh();
            Vector3d sv0 = Vector3d.Zero, sv1 = Vector3d.Zero, sv2 = Vector3d.Zero;
            sphere.GetTriVertices(328, ref sv0, ref sv1, ref sv2);
            Vector3d a150 = new Vector3d(1.3461676049069583E+45, -4.662188049442689E+44, 3.88990127411678E+44);
            Vector3d b150 = new Vector3d(1.4553282982174684E+45, 6.278406968611161E+43, -9.113066458755628E+44);
            double r150 = 1.42724769270596E+40;

            foreach (int exp in new[] { 150, 0 }) {
                foreach (double sign in new[] { 1.0, -1.0 }) {
                    Vector3d v0 = sign * (exp == 0 ? sv0 : new Vector3d(ExactPoint3.ScaleB(sv0.x, exp), ExactPoint3.ScaleB(sv0.y, exp), ExactPoint3.ScaleB(sv0.z, exp)));
                    Vector3d v1 = sign * (exp == 0 ? sv1 : new Vector3d(ExactPoint3.ScaleB(sv1.x, exp), ExactPoint3.ScaleB(sv1.y, exp), ExactPoint3.ScaleB(sv1.z, exp)));
                    Vector3d v2 = sign * (exp == 0 ? sv2 : new Vector3d(ExactPoint3.ScaleB(sv2.x, exp), ExactPoint3.ScaleB(sv2.y, exp), ExactPoint3.ScaleB(sv2.z, exp)));
                    int shift = exp - 150;
                    Vector3d a = sign * (shift == 0 ? a150 : new Vector3d(ExactPoint3.ScaleB(a150.x, shift), ExactPoint3.ScaleB(a150.y, shift), ExactPoint3.ScaleB(a150.z, shift)));
                    Vector3d b = sign * (shift == 0 ? b150 : new Vector3d(ExactPoint3.ScaleB(b150.x, shift), ExactPoint3.ScaleB(b150.y, shift), ExactPoint3.ScaleB(b150.z, shift)));
                    double r = shift == 0 ? r150 : ExactPoint3.ScaleB(r150, shift);

                    var tris = new List<Vector3d> { v0, v1, v2 };
                    var fast = new AlphaWrapOracle(tris, new List<Vector3d>()) { CountStatsForTests = true };
                    var exact = new AlphaWrapOracle(tris, new List<Vector3d>()) { ForceExactPathForTests = true };
                    Assert.True(fast.UsesFastFirstEntry(a, b, r));
                    Assert.Equal(0.40851770980119523, fast.FirstEntryBruteForce(a, b, r));
                    double te = exact.FirstEntry(a, b, r);
                    double tf = fast.FirstEntry(a, b, r);
                    Assert.Equal(-1.0, te);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                    Assert.True(fast.FastEntryAncestorChecks > 0, $"expected Stage-2 ancestor check at 2^{exp} (sign={sign})");
                    Assert.True(fast.FastEntryFallbacks > 0, $"expected full fallback at 2^{exp} (sign={sign})");
                }
            }
        }

        // Near-tangent sweep: 20,000 ulps above r for r in {1e-2, 1e-3, 1e-4} (60,003 queries).
        // Fast path must equal forced #1730 bit for bit on every query and fire the band fallback on the overshoot subset.
        [Fact]
        public void FirstEntry_NearTangentUlpSweep_MatchesExactBitForBit()
        {
            var fast = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { CountStatsForTests = true };
            var exact = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { ForceExactPathForTests = true };
            foreach (double r in new[] { 1e-2, 1e-3, 1e-4 }) {
                long beforeFallbacks = fast.FastEntryFallbacks;
                long baseBits = BitConverter.DoubleToInt64Bits(r);
                for (int u = 0; u <= 20000; ++u) {
                    double x = BitConverter.Int64BitsToDouble(baseBits + u);
                    Vector3d a = new Vector3d(x, -1.0, 0.0);
                    Vector3d b = new Vector3d(x, 1.0, 0.0);
                    double tf = fast.FirstEntry(a, b, r);
                    double te = exact.FirstEntry(a, b, r);
                    if (BitConverter.DoubleToInt64Bits(te) != BitConverter.DoubleToInt64Bits(tf))
                        Assert.Fail($"mismatch at r={r}, ulp+{u} (x={x:R}): fast={tf:R}, exact={te:R}");
                }
                Assert.True(fast.FastEntryFallbacks > beforeFallbacks, $"expected near-tangent fallbacks for r={r}");
            }
        }

        // Direct test of DiscBandForTests (2^k scale invariance, normal range, overshoot coverage) plus a 3-leaf BVH
        // ordering case where a grazing sphere_entry hit at t_hit precedes the segment's entry into that leaf's
        // r-box (t_box > t_W > t_hit): without discBand in RFast, visiting c_W first shrinks best below t_box and
        // prunes Leaf u, missing #1730's earlier hit (kills narrowing discBand to 0 in production).
        [Fact]
        public void DiscBand_ScaleInvariantAndPreventsChildOrderPruningMismatch()
        {
            // 1. Bit-exact 2^k scale invariance and finite normal-range endpoints
            foreach (double r in new[] { 0.0, 1e-4, 1e-3, 1e-2, 0.5, 1.0 }) {
                double b0 = AlphaWrapOracle.DiscBandForTests(1.0, r);
                Assert.True(b0 > 0 && MathUtil.IsFinite(b0));
                foreach (int k in new[] { -150, -30, 30, 150 }) {
                    double scaled = AlphaWrapOracle.DiscBandForTests(ExactPoint3.ScaleB(1.0, k), ExactPoint3.ScaleB(r, k));
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(b0, k)),
                        BitConverter.DoubleToInt64Bits(scaled));
                }
            }
            double atLo = ExactPoint3.ScaleB(1.0, -200);
            double atHi = ExactPoint3.ScaleB(1.0, 200);
            Assert.True(MathUtil.IsFinite(AlphaWrapOracle.DiscBandForTests(atHi, atLo)));
            Assert.True(AlphaWrapOracle.DiscBandForTests(atLo, atLo) > 0);
            // Must strictly exceed the coordinator counterexample overshoot (~4.9e-14 at qMax=1, r=1e-3)
            double cx = BitConverter.Int64BitsToDouble(0x3F50624DD2F1D9FDL);
            Assert.True(AlphaWrapOracle.DiscBandForTests(1.0, 1e-3) > (cx - 1e-3) * 100.0);

            // 2. 3-leaf BVH child-order-reversal trap (kills zeroing discBand in FirstEntry production code even with win_path_certain!):
            //    Segment a -> a + d with d = (2, 1e-5, 1e-6), r = 1e-4 passes origin (Leaf u inside subtree c_u) at y = -(r + 6.43e-13):
            //      - sphere_entry on origin hits at t_hit_B ~ 0.50000000025 via discriminant overshoot, while Leaf u's exact
            //        box entry (limited by Min.y = 0) is t_exact_B ~ 0.5000000643 and its no-disc fast entry is ~0.5000000636;
            //      - subtree c_u (Min.y = y_su) enters at t_exact_cu = 0.500000025 < t_exact_cW = 0.500000026 (subtree c_W,
            //        limited by Min.z = z_cW), so #1730 visits c_u first, enters Leaf u, and returns t_hit_B;
            //      - WITHOUT discBand, BoxSlackFactor/dz shifts c_W's fast entry to ~0.5000000189 < t_no_disc_cu (~0.5000000243),
            //        reversing child order so fast visits c_W first, finds a win_path_certain hit on pW at t_hit_W ~ 0.5000000409
            //        (inner entry ~0.5000000296 < t_hit_W), and then PRUNES Leaf u (0.5000000636 > 0.5000000409), returning t_hit_W != t_hit_B;
            //      - WITH discBand in RFast, Leaf u's fast entry shifts earlier than t_hit_B, so fast visits Leaf u and matches #1730.
            double r2 = 1e-4;
            double dy = 1e-5, dz = 1e-6;
            double y0 = r2 + 643 * 1e-15;
            Vector3d a = new Vector3d(-1.0, -y0 - 0.5 * dy, -0.5 * dz);
            Vector3d d = new Vector3d(2.0, dy, dz);
            Vector3d b = a + d;
            double ySu = a.y + 0.500000025 * dy + r2;
            double zCw = a.z + 0.500000026 * dz + r2;
            double distZ = zCw - (a.z + 0.500000040 * dz);
            double dxBall = Math.Sqrt(r2 * r2 - distZ * distZ);
            Vector3d pW = new Vector3d(a.x + 0.500000040 * d.x + dxBall, a.y + 0.500000040 * d.y, zCw);
            var pts = new List<Vector3d> {
                // Subtree c_u (6 pts, z <= 0, splits on x): Leaf u (x <= 0, Min.y = 0) + sibling s_u (x = 0.5, Min.y = ySu)
                Vector3d.Zero,
                new Vector3d(-0.2, 0.1, -0.5),
                new Vector3d(-0.2, 0.1, -0.6),
                new Vector3d(0.5, ySu, -0.1),
                new Vector3d(0.5, 0.1, -0.2),
                new Vector3d(0.5, 0.1, -0.3),
                // Subtree c_W (6 pts, z >= zCw): LeafWin containing pW (Min.z = zCw) + far dummy leaf
                pW,
                new Vector3d(0.1, 0.1, 0.1),
                new Vector3d(0.1, 0.1, 0.15),
                new Vector3d(0.1, 0.1, 0.5),
                new Vector3d(0.1, 0.1, 0.6),
                new Vector3d(0.1, 0.1, 0.7),
            };
            var fast = new AlphaWrapOracle(new List<Vector3d>(), pts) { CountStatsForTests = true };
            var exact = new AlphaWrapOracle(new List<Vector3d>(), pts) { ForceExactPathForTests = true };
            Assert.True(fast.UsesFastFirstEntry(a, b, r2));
            double te = exact.FirstEntry(a, b, r2);
            double tf = fast.FirstEntry(a, b, r2);
            Assert.True(te >= 0 && te < 0.500000005, $"expected Leaf u hit ~0.50000000025, got {te:R}");
            Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
            Assert.Equal(1, fast.FastEntryCalls);
        }

        // High-aspect-ratio kind == 2 sliver triangles (R1): pn = Unit(SafeCross(e1, e2)) can tilt by O(eps * lmax / |e1 x e2|),
        // shifting slab_entry's projected triangle outside the 3D AABB. Both the per-node sliver path (invSin > 1e7, h = 1.5e-14
        // and h = 1e-10) and the global-bound path (invSin <= 1e7, h = 1e-6) must match #1730 bit for bit under child-order reversal.
        [Fact]
        public void FirstEntry_HighAspectSliverTriangle_MatchesExactBitForBit()
        {
            // 1. Exact reviewer counterexample (h = 1.5e-14, n2/lmax^2 ~ 2.1e-28 > 1e-28, invSin > 1e7 per-node path)
            {
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = new Vector3d(1.0, 0.7, 0.3);
                double ts = 0.9141592653589793;
                double h = 1.5e-14;
                Vector3d p2 = new Vector3d(ts * 1.0 - 0.7 * h, ts * 0.7 + 1.0 * h, ts * 0.3);
                var tris = new List<Vector3d> { p0, p1, p2 };

                Vector3d a = new Vector3d(0.9990578202930306, 0.6993364393949002, 0.3086422441677046);
                Vector3d b = new Vector3d(0.9990568202930306, 0.6993464393949002, 0.2915577580293603);
                double r = 1e-4;
                Vector3d d = b - a;
                double zSu = a.z + 0.49 * d.z - r;
                double xCw = a.x + 0.491 * d.x - r;
                double distX = (a.x + 0.492 * d.x) - xCw;
                double dyBall = Math.Sqrt(r * r - distX * distX);
                Vector3d pW = new Vector3d(xCw, a.y + 0.492 * d.y + dyBall, a.z + 0.492 * d.z);

                var pts = new List<Vector3d> {
                    new Vector3d(0.0, 0.7, -0.05),
                    new Vector3d(0.1, 0.7, -0.05),
                    new Vector3d(-0.8, 0.7, zSu),
                    new Vector3d(-0.8, 0.7, -0.06),
                    new Vector3d(-0.8, 0.7, -0.07),
                    pW,
                    new Vector3d(0.5, 0.6, pW.z),
                    new Vector3d(0.5, 0.8, pW.z),
                    new Vector3d(0.5, 0.7, 2.5),
                    new Vector3d(0.5, 0.7, 2.6),
                    new Vector3d(0.5, 0.7, 2.7),
                };
                var fast = new AlphaWrapOracle(tris, pts) { CountStatsForTests = true };
                var exact = new AlphaWrapOracle(tris, pts) { ForceExactPathForTests = true };
                Assert.Equal(1, fast.Triangles);
                Assert.True(fast.UsesFastFirstEntry(a, b, r));
                double te = exact.FirstEntry(a, b, r);
                double tf = fast.FirstEntry(a, b, r);
                Assert.True(te >= 0 && te < 0.45, $"expected sliver triangle hit ~0.40, got {te:R}");
                Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                Assert.Equal(1, fast.FastEntryCalls);
            }

            // 2. Moderate slivers spanning both per-node (h = 1e-10, invSin ~ 1e10) and global (h = 1e-6, invSin ~ 1e6) branches
            foreach (var (h, r) in new[] { (1e-10, 1e-4), (1e-6, 0.1) }) {
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = new Vector3d(1.0, 0.7, 0.3);
                double ts = 0.9141592653589793;
                Vector3d p2 = new Vector3d(ts * 1.0 - 0.7 * h, ts * 0.7 + 1.0 * h, ts * 0.3);
                var tris = new List<Vector3d> { p0, p1, p2 };
                var pts = new List<Vector3d> {
                    new Vector3d(0.0, 0.7, -0.2), new Vector3d(0.1, 0.7, -0.2),
                    new Vector3d(-0.8, 0.7, -0.2), new Vector3d(-0.8, 0.7, -0.3),
                    new Vector3d(0.5, 0.6, 1.5), new Vector3d(0.5, 0.8, 1.5),
                    new Vector3d(0.5, 0.7, 2.5), new Vector3d(0.5, 0.7, 2.6),
                };
                var fast = new AlphaWrapOracle(tris, pts);
                var exact = new AlphaWrapOracle(tris, pts) { ForceExactPathForTests = true };
                Assert.Equal(1, fast.Triangles);
                var rnd = new Random(h < 1e-8 ? 71 : 73);
                for (int k = 0; k < 200; ++k) {
                    Vector3d c = (1.0 - 0.1 * rnd.NextDouble()) * p1;
                    Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    if (dir.LengthSquared < 1e-6) dir = Vector3d.AxisZ;
                    dir.Normalize();
                    Vector3d a = c + (2.0 * r + 0.01) * dir;
                    Vector3d b = c - (2.0 * r + 0.01) * dir;
                    double tf = fast.FirstEntry(a, b, r);
                    double te = exact.FirstEntry(a, b, r);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(te), BitConverter.DoubleToInt64Bits(tf));
                }
            }
        }

        // TetrahedronTouches slab-band fallback: a tet inside the slab band [DMax + margin, DMax + slabMargin]
        // must trigger the fallback to #1730 on a hit and agree with forced #1730 everywhere.
        // Uses a 45-deg tilted planar patch on x + y = 0 (AABB [-1, 1]^2 x [0, 1] so box_box_apart passes) plus a
        // point at (0, 0, 0.5) and an inverted-apex tet whose 4 faces are all tilted away from N = (1, 1, 0)/sqrt(2),
        // so tet_primitive_touch on the point returns true even at h = margin + 150*eps where #1730's slab test prunes
        // (returns false): kills disabling the hitSlabBand fallback in tet_rec_fast.
        [Fact]
        public void TetrahedronTouches_SlabBandFallback_MatchesExact()
        {
            // Tilted patch on x + y = 0 + point at (0, 0, 0.5) in the same leaf => root slab N = (1, 1, 0)/sqrt(2), DMin = DMax = 0
            var tris = new List<Vector3d> {
                new Vector3d(-1, 1, 0), new Vector3d(1, -1, 0), new Vector3d(1, -1, 1),
                new Vector3d(-1, 1, 0), new Vector3d(1, -1, 1), new Vector3d(-1, 1, 1),
            };
            var pts = new List<Vector3d> { new Vector3d(0, 0, 0.5) };
            var fast = new AlphaWrapOracle(tris, pts) { CountStatsForTests = true };
            var exact = new AlphaWrapOracle(tris, pts) { ForceExactPathForTests = true };

            Vector3d n = new Vector3d(1, 1, 0).Normalized;
            Vector3d u = new Vector3d(1, -1, 0).Normalized;
            Vector3d w = Vector3d.AxisZ;
            Vector3d p0 = new Vector3d(0, 0, 0.5);
            double margin = 0.1;
            double eps = MathUtil.Epsilon;
            int exactPrunedWhileFastHitBand = 0;
            for (int k = -4; k <= 300; ++k) {
                double h = margin + k * eps;
                Vector3d v0 = p0 + h * n;
                Vector3d v1 = p0 + (h + 0.05) * n + 0.2 * u;
                Vector3d v2 = p0 + (h + 0.15) * n - 0.1 * u + 0.2 * w;
                Vector3d v3 = p0 + (h + 0.25) * n - 0.1 * u - 0.2 * w;
                Assert.True(fast.UsesFastTetrahedron(v0, v1, v2, v3, margin));
                long beforeFb = fast.FastTetFallbacks;
                bool bf = fast.TetrahedronTouches(v0, v1, v2, v3, margin);
                bool be = exact.TetrahedronTouches(v0, v1, v2, v3, margin);
                Assert.Equal(be, bf);
                if (!be && fast.FastTetFallbacks > beforeFb) exactPrunedWhileFastHitBand++;
            }
            Assert.True(fast.FastTetCalls > 300);
            Assert.True(fast.FastTetFallbacks > 0, "expected slab-band fallback to fire on inverted-apex tet");
            Assert.True(exactPrunedWhileFastHitBand > 0, "expected cases where #1730 slab pruned and fast fell back from true to false");
        }

        // End-to-end MeshAlphaWrap: fast path matches #1730 exact path on wrap inputs, is valid (closed, manifold, finite),
        // deterministic on reuse, invariant under Similarity.All(), and bit-identical to Identity across exact 2^k frames (Pow2Small, Pow2Large).
        [Fact]
        public void MeshAlphaWrap_FastPathMatchesExactPath_BitIdenticalAndInvariant()
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 5 }.Generate().MakeDMesh();
            // Open a patch to make it an open shell + add an offset component
            var editor = new MeshEditor(input);
            editor.RemoveTriangles(input.TriangleIndices().Where(tid => input.GetTriCentroid(tid).z > 0.7).ToList(), false);
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.9, 0, 0), new Vector3d(0.4, 0.4, 0.4)) }.Generate().MakeDMesh();
            MeshEditor.Append(box, input);

            var fastWrap = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, CountOracleStatsForTests = true };
            var exactWrap = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, ForceExactOracleForTests = true };
            Assert.True(fastWrap.Compute());
            Assert.True(exactWrap.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, fastWrap.Status);
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, exactWrap.Status);
            Assert.True(fastWrap.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fastWrap.Result, true));
            Assert.Equal(HashMesh(exactWrap.Result), HashMesh(fastWrap.Result));
            Assert.Equal(exactWrap.Result.TriangleCount, fastWrap.Result.TriangleCount);
            Assert.True(fastWrap.OracleForTests.FastEntryCalls > 0);
            Assert.True(fastWrap.OracleForTests.FastTetCalls > 0);
            Assert.True(fastWrap.OracleForTests.FastEntryFallbacks * 100 < fastWrap.OracleForTests.FastEntryCalls,
                $"unexpected entry fallback rate: {fastWrap.OracleForTests.FastEntryFallbacks}/{fastWrap.OracleForTests.FastEntryCalls}");
            Assert.True(fastWrap.OracleForTests.FastTetFallbacks * 100 < fastWrap.OracleForTests.FastTetCalls,
                $"unexpected tet fallback rate: {fastWrap.OracleForTests.FastTetFallbacks}/{fastWrap.OracleForTests.FastTetCalls}");

            // Parallel determinism + concurrent fast-path / Interlocked stats check (MaxThreads = 4 vs MaxThreads = 1)
            var parWrap = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 4, CountOracleStatsForTests = true };
            Assert.True(parWrap.Compute());
            Assert.Equal(HashMesh(fastWrap.Result), HashMesh(parWrap.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(parWrap.Result, true));
            Assert.True(parWrap.OracleForTests.FastEntryCalls > 0);
            Assert.True(parWrap.OracleForTests.FastTetCalls > 0);
            Assert.True(parWrap.OracleForTests.FastEntryFallbacks * 100 < parWrap.OracleForTests.FastEntryCalls);
            Assert.True(parWrap.OracleForTests.FastTetFallbacks * 100 < parWrap.OracleForTests.FastTetCalls);

            // Reuse check: running Compute() a second time on the same instance gives the same bit-identical result
            string firstHash = HashMesh(fastWrap.Result);
            Assert.True(fastWrap.Compute());
            Assert.Equal(firstHash, HashMesh(fastWrap.Result));

            // Similarity.All() invariance: fast == exact in every frame, every result is clean (closed, manifold, finite,
            // no self-intersections), and every exact 2^k frame (Pow2Small, Pow2Large, etc.) matches Identity bit for bit.
            var idWrap = new MeshAlphaWrap(input) { RelativeAlpha = 7, RelativeOffset = 70 };
            Assert.True(idWrap.Compute());
            string identityHash = HashMesh(idWrap.Result);
            int exactFrameCount = 0;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = new DMesh3(input);
                MeshTransforms.PerVertexTransform(moved, sim.Apply);
                var fw = new MeshAlphaWrap(moved) { RelativeAlpha = 7, RelativeOffset = 70 };
                var ew = new MeshAlphaWrap(moved) { RelativeAlpha = 7, RelativeOffset = 70, ForceExactOracleForTests = true };
                Assert.True(fw.Compute(), sim.Name);
                Assert.True(ew.Compute(), sim.Name);
                Assert.True(fw.Result.IsClosed(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(fw.Result, true));
                Assert.Equal(HashMesh(ew.Result), HashMesh(fw.Result));
                if (sim.IsExact) {
                    exactFrameCount++;
                    DMesh3 unmoved = new DMesh3(fw.Result);
                    MeshTransforms.PerVertexTransform(unmoved, p => sim.Inverse(p));
                    Assert.Equal(identityHash, HashMesh(unmoved));
                }
            }
            Assert.True(exactFrameCount >= 3, $"expected Identity + Pow2Small + Pow2Large exact frames, got {exactFrameCount}");
        }

        // (#2496) Fast-entry band-bloat guard: bit-identical with guard ON, guard OFF, and #1730 exact path across
        // every frame of Similarity.All() (2^k frames bit-for-bit against Identity, including UTM and rotated/1e-3/UTM),
        // plus reuse and parallel determinism on the UTM frame.
        [Fact]
        public void FastEntryBandGuard_BitIdenticalOverSimilarityAll_IncludingUtm()
        {
            // 1. Direct AlphaWrapOracle.FirstEntry check over Similarity.All() on a multi-node input
            var baseTris = BuildTestInput(out var basePts);
            var rnd = new Random(2496);
            var baseQueries = new List<(Vector3d a, Vector3d b, double r)>();
            for (int k = 0; k < 60; ++k) {
                double r = k % 6 == 0 ? 0.0 : (k % 2 == 0 ? 1e-3 : 0.03);
                Vector3d a = new Vector3d(1.5 * rnd.NextDouble() - 0.1, 1.5 * rnd.NextDouble() - 0.1, 0.9 * rnd.NextDouble() - 0.1);
                Vector3d b = a + 0.5 * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                baseQueries.Add((a, b, r));
            }
            var idOracle = new AlphaWrapOracle(baseTris, basePts) { CountStatsForTests = true };
            long[] idBits = baseQueries.Select(q => BitConverter.DoubleToInt64Bits(idOracle.FirstEntry(q.a, q.b, q.r))).ToArray();
            long idOracleCalls = idOracle.FastEntryCalls;
            Assert.Equal(baseQueries.Count, idOracleCalls);

            foreach (Similarity sim in Similarity.All()) {
                var mTris = baseTris.Select(sim.Apply).ToList();
                var mPts = basePts.Select(sim.Apply).ToList();
                var guarded = new AlphaWrapOracle(mTris, mPts) { CountStatsForTests = true };
                var unguarded = new AlphaWrapOracle(mTris, mPts) { DisableFastEntryBandGuardForTests = true, CountStatsForTests = true };
                var exact = new AlphaWrapOracle(mTris, mPts) { ForceExactPathForTests = true };

                for (int k = 0; k < baseQueries.Count; ++k) {
                    var (a0, b0, r0) = baseQueries[k];
                    Vector3d a = sim.Apply(a0), b = sim.Apply(b0);
                    double r = sim.ApplyLength(r0);
                    long bg = BitConverter.DoubleToInt64Bits(guarded.FirstEntry(a, b, r));
                    long bu = BitConverter.DoubleToInt64Bits(unguarded.FirstEntry(a, b, r));
                    long be = BitConverter.DoubleToInt64Bits(exact.FirstEntry(a, b, r));
                    Assert.Equal(be, bg);
                    Assert.Equal(be, bu);
                    if (sim.IsExact)
                        Assert.Equal(idBits[k], bg);
                }
                if (sim.IsExact)
                    Assert.Equal(idOracleCalls, guarded.FastEntryCalls);
                if (sim.Translation == Vector3d.Zero) {
                    Assert.Equal(baseQueries.Count, guarded.FastEntryCalls);
                } else {
                    // UTM frames: discBand ~ 2.72 bloats the ~2.2-diag (or 2.2e-3-diag) tree, so guarded takes #1730
                    Assert.Equal(0, guarded.FastEntryCalls);
                    Assert.Equal(baseQueries.Count, unguarded.FastEntryCalls);
                }
            }

            // 2. End-to-end MeshAlphaWrap over Similarity.All(): guard ON == guard OFF == forced #1730 bit for bit
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 4 }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.9, 0, 0), new Vector3d(0.4, 0.4, 0.4)) }.Generate().MakeDMesh();
            MeshEditor.Append(box, input);

            var idWrap = new MeshAlphaWrap(input) { RelativeAlpha = 8, RelativeOffset = 80, MaxThreads = 1, CountOracleStatsForTests = true };
            Assert.True(idWrap.Compute());
            string idHash = HashMesh(idWrap.Result);
            long idWrapFastCalls = idWrap.OracleForTests.FastEntryCalls;
            Assert.True(idWrapFastCalls > 0);

            int utmChecked = 0, exactChecked = 0;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(input, sim);
                var gw = new MeshAlphaWrap(moved) { RelativeAlpha = 8, RelativeOffset = 80, CenterInput = false, MaxThreads = 1, CountOracleStatsForTests = true };
                var uw = new MeshAlphaWrap(moved) { RelativeAlpha = 8, RelativeOffset = 80, CenterInput = false, MaxThreads = 1, DisableFastEntryBandGuardForTests = true, CountOracleStatsForTests = true };
                var ew = new MeshAlphaWrap(moved) { RelativeAlpha = 8, RelativeOffset = 80, CenterInput = false, MaxThreads = 1, ForceExactOracleForTests = true };
                Assert.True(gw.Compute(), sim.Name);
                Assert.True(uw.Compute(), sim.Name);
                Assert.True(ew.Compute(), sim.Name);
                Assert.True(gw.Result.IsClosed(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(gw.Result, true));
                string gh = HashMesh(gw.Result);
                Assert.Equal(HashMesh(ew.Result), gh);
                Assert.Equal(HashMesh(uw.Result), gh);

                if (sim.IsExact) {
                    exactChecked++;
                    DMesh3 unmoved = new DMesh3(gw.Result);
                    MeshTransforms.PerVertexTransform(unmoved, p => sim.Inverse(p));
                    Assert.Equal(idHash, HashMesh(unmoved));
                    Assert.Equal(idWrapFastCalls, gw.OracleForTests.FastEntryCalls);
                }
                if (sim.Translation == Vector3d.Zero) {
                    Assert.True(gw.OracleForTests.FastEntryCalls > 0, sim.Name);
                } else {
                    utmChecked++;
                    Assert.Equal(0, gw.OracleForTests.FastEntryCalls);
                    Assert.True(uw.OracleForTests.FastEntryCalls > 0, sim.Name);
                }
            }
            Assert.Equal(2, utmChecked);
            Assert.True(exactChecked >= 3);

            // 3. Reuse and parallel determinism on rotated, scale 1e-3, utm
            DMesh3 utmMesh = Invariance.Transformed(input, Similarity.RotatedUtmMillimetre);
            var reuseWrap = new MeshAlphaWrap(utmMesh) { RelativeAlpha = 8, RelativeOffset = 80, CenterInput = false, MaxThreads = 1, CountOracleStatsForTests = true };
            Assert.True(reuseWrap.Compute());
            string h1 = HashMesh(reuseWrap.Result);
            Assert.Equal(0, reuseWrap.OracleForTests.FastEntryCalls);
            Assert.True(reuseWrap.Compute());
            Assert.Equal(h1, HashMesh(reuseWrap.Result));
            Assert.Equal(0, reuseWrap.OracleForTests.FastEntryCalls);

            var parWrap = new MeshAlphaWrap(utmMesh) { RelativeAlpha = 8, RelativeOffset = 80, CenterInput = false, MaxThreads = 4, CountOracleStatsForTests = true };
            Assert.True(parWrap.Compute());
            Assert.Equal(h1, HashMesh(parWrap.Result));
            Assert.Equal(0, parWrap.OracleForTests.FastEntryCalls);
        }

        // (#2496) Work assertion on PassageWrapTests.Part("angled") in rotated, scale 1e-3, utm (fails on master, where
        // FastEntryCalls was 6,197 and BVH pruning collapsed for ~8 s), plus scale-invariant threshold boundary checks
        // across 2^k scales (kills dropping either ratio, dropping single-leaf handling, or introducing absolute constants).
        [Fact]
        public void FastEntryBandGuard_RotatedUtmMillimetre_SkipsBloatedFastPath_AndRespectsScaleInvariantThresholds()
        {
            // 1. Regression case from #2496: PassageWrap angled part (14,432 tris) in rotated, scale 1e-3, utm
            DMesh3 part = Invariance.Transformed(PassageWrapTests.Part("angled"), Similarity.RotatedUtmMillimetre);
            double alpha = 2.432e-3, offset = alpha / 30.0;
            var guarded = new MeshAlphaWrap(part) { Alpha = alpha, Offset = offset, CenterInput = false, MaxThreads = 1, CountOracleStatsForTests = true };
            var exact = new MeshAlphaWrap(part) { Alpha = alpha, Offset = offset, CenterInput = false, MaxThreads = 1, ForceExactOracleForTests = true };
            Assert.True(guarded.Compute());
            Assert.True(exact.Compute());
            Assert.True(guarded.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(guarded.Result, true));
            Assert.Equal(HashMesh(exact.Result), HashMesh(guarded.Result));
            // Fails on master (where FastEntryCalls was ~6,197 with discBand = 54.3x diag)
            Assert.Equal(0, guarded.OracleForTests.FastEntryCalls);

            // 2. Scale-invariant boundary checks across exact 2^k scales (no absolute constants)
            var baseTris = BuildTestInput(out var basePts);
            Vector3d utmShift = Similarity.Utm.Translation;
            foreach (int exp in new[] { -40, 0, 40 }) {
                double s = ExactPoint3.ScaleB(1.0, exp);
                var origTris = baseTris.Select(p => s * p).ToList();
                var origPts = basePts.Select(p => s * p).ToList();
                var origOracle = new AlphaWrapOracle(origTris, origPts);

                // 2a. Origin-centered with r == 0: band > 0.5 * r holds, but band << treeDiag / 1024 => stays on fast path
                //     (kills dropping the treeDiag ratio half of the && guard). Also bracket FastBandMaxRatioDiag = 2^-10:
                //     treeDiag ~ 2.13 * s => treeDiag / 1024 ~ 2.08e-3 * s; with r = 0, discBand ~ 4.77e-7 * qMax:
                //       qMax = 2000 * s => band ~ 9.54e-4 * s < 2.08e-3 * s => fast path;
                //       qMax = 8000 * s => band ~ 3.81e-3 * s > 2.08e-3 * s => exact path.
                Assert.True(origOracle.UsesFastFirstEntry(s * new Vector3d(0.1, 0.2, 0.3), s * new Vector3d(1.1, 0.8, 0.4), 0.0), $"exp={exp}");
                Vector3d nearB = s * new Vector3d(0.5, 0.5, 0.3);
                Assert.True(origOracle.UsesFastFirstEntry(s * new Vector3d(2000, 0.2, 0.3), nearB, 0.0), $"exp={exp}");
                Assert.False(origOracle.UsesFastFirstEntry(s * new Vector3d(8000, 0.2, 0.3), nearB, 0.0), $"exp={exp}");

                // 2b. Origin-centered mesh with a far query endpoint (qMax = 1e7 * s): discBand ~ 4.77 * s > diag / 1024 and > 0.5 * r => falls back
                Vector3d farA = s * new Vector3d(1e7, 0.2, 0.3);
                Assert.False(origOracle.UsesFastFirstEntry(farA, nearB, 0.01 * s), $"exp={exp}");
                var origExact = new AlphaWrapOracle(origTris, origPts) { ForceExactPathForTests = true };
                Assert.Equal(
                    BitConverter.DoubleToInt64Bits(origExact.FirstEntry(farA, nearB, 0.01 * s)),
                    BitConverter.DoubleToInt64Bits(origOracle.FirstEntry(farA, nearB, 0.01 * s)));

                // 2c. Far-from-origin (UTM-scaled) multi-node mesh:
                //     At qMax ~ 5.712e6 * s, compute_disc_band uses the linear branch 512 * eps * qMax^2 / r ~ 3.71 * s^2 / r
                //     for r >= 1.36 * s (above treeDiag / 1024 ~ 2.08e-3 * s), bracketing FastBandMaxRatioR = 0.5 tightly:
                //       r = 0.05 * s => band ~ 2.724 * s > 0.025 * s => exact path (false)
                //       r = 2.0  * s => band ~ 1.855 * s > 1.0   * s => exact path (false)
                //       r = 3.0  * s => band ~ 1.237 * s < 1.5   * s => fast path  (true; kills dropping the r half of &&)
                Vector3d shift = s * utmShift;
                var farTris = baseTris.Select(p => s * p + shift).ToList();
                var farPts = basePts.Select(p => s * p + shift).ToList();
                var farOracle = new AlphaWrapOracle(farTris, farPts);
                var farUnguarded = new AlphaWrapOracle(farTris, farPts) { DisableFastEntryBandGuardForTests = true };
                Vector3d qa = shift + s * new Vector3d(0.1, 0.2, 0.3);
                Vector3d qb = shift + s * new Vector3d(1.1, 0.8, 0.4);
                Assert.False(farOracle.UsesFastFirstEntry(qa, qb, 0.05 * s), $"exp={exp}");
                Assert.True(farUnguarded.UsesFastFirstEntry(qa, qb, 0.05 * s), $"exp={exp}");
                Assert.False(farOracle.UsesFastFirstEntry(qa, qb, 2.0 * s), $"exp={exp}");
                Assert.True(farOracle.UsesFastFirstEntry(qa, qb, 3.0 * s), $"exp={exp}");

                // 2d. Single-leaf oracle (nd[0].Count > 0) at UTM with tiny r => stays on fast path (no BVH hierarchy to collapse)
                var singleLeaf = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { shift + s * new Vector3d(0.5, 0, 0) });
                Assert.True(singleLeaf.UsesFastFirstEntry(qa, qb, 1e-6 * s), $"exp={exp}");

                // 2e. Multi-node coincident points (treeDiag == 0, > LeafSize primitives): falls back for tiny r, stays fast for large r, exact match
                var dupPts = Enumerable.Repeat(shift + s * new Vector3d(0.5, 0.5, 0.3), 8).ToList();
                var dupOracle = new AlphaWrapOracle(new List<Vector3d>(), dupPts);
                var dupExact = new AlphaWrapOracle(new List<Vector3d>(), dupPts) { ForceExactPathForTests = true };
                Assert.False(dupOracle.UsesFastFirstEntry(qa, qb, 1e-6 * s), $"exp={exp}");
                Assert.True(dupOracle.UsesFastFirstEntry(qa, qb, 3.0 * s), $"exp={exp}");
                Assert.Equal(
                    BitConverter.DoubleToInt64Bits(dupExact.FirstEntry(qa, qb, 1e-6 * s)),
                    BitConverter.DoubleToInt64Bits(dupOracle.FirstEntry(qa, qb, 1e-6 * s)));
            }
        }

        static string HashMesh(DMesh3 mesh)
        {
            var compacted = new DMesh3(mesh, true);
            using (var sha = SHA256.Create()) {
                var bytes = new List<byte>(compacted.VertexCount * 24 + compacted.TriangleCount * 12);
                foreach (int vid in compacted.VertexIndices()) {
                    Vector3d v = compacted.GetVertex(vid);
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.x)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.y)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.z)));
                }
                foreach (int tid in compacted.TriangleIndices()) {
                    Index3i t = compacted.GetTriangle(tid);
                    bytes.AddRange(BitConverter.GetBytes(t.a));
                    bytes.AddRange(BitConverter.GetBytes(t.b));
                    bytes.AddRange(BitConverter.GetBytes(t.c));
                }
                return BitConverter.ToString(sha.ComputeHash(bytes.ToArray())).Replace("-", "");
            }
        }
    }
}
