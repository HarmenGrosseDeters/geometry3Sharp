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
    /// Tests for the normal-range fast BVH pruning path in AlphaWrapOracle (#2226 Lever A):
    ///   - direct enclosure over #1730's ExactInterval.Down/Up clip and slab bounds,
    ///   - normal-range guard boundaries and fallback outside [2^-200, 2^200],
    ///   - differential verification against the #1730 exact path on random, near-tangent, UTM and extreme-scale queries
    ///     (at least as conservative as #1730 against the true geometry; differs only on near-tangent queries within ~10 eps*qMax
    ///     at box faces and ~120 eps*qMax at slabs, where FirstEntry agrees with FirstEntryBruteForce),
    ///   - pinned near-tangent counterexample (fast == FirstEntryBruteForce, forced #1730 == -1),
    ///   - MeshAlphaWrap fast vs exact output, Similarity.All() invariance (exact 2^k frames bit-identical to Identity), reuse, and determinism.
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

        // Direct enclosure test: for every normal-range interval in [0, 1], clip_fast strictly encloses #1730's
        // ExactInterval.Down/Up clip (both dir > 0, dir < 0, and dir == 0). The adversarial M ~ 1, t ~ 1 corner
        // also kills halving BoxSlackFactor (12 -> 6 violates tb_fast >= tb_1730 by 0.5 eps).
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
            var fastOracle = new AlphaWrapOracle(tris, points);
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

        // Pinned N1 near-tangent counterexample: #1730's ~1.5-ulp box bracket prunes a node whose sphere_entry
        // reports a hit ~8.3e-16 past r, while the fast box (r + 12*eps*qMax) keeps the node and agrees with FirstEntryBruteForce.
        [Fact]
        public void FirstEntry_NearTangentCounterexample_FastMatchesBruteForceWhereExactPrunes()
        {
            double x = BitConverter.Int64BitsToDouble(0x3fb99999999999d6L); // 0x1.99999999999d6p-4 (~0.1 + 8.327e-16)
            double r = 0.1;
            Vector3d a = new Vector3d(x, -0.9, 0.0);
            Vector3d b = new Vector3d(x, 0.9, 0.0);
            var fast = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero });
            var exact = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero }) { ForceExactPathForTests = true };

            Assert.True(fast.UsesFastFirstEntry(a, b, r));
            double brute = fast.FirstEntryBruteForce(a, b, r);
            Assert.Equal(0.5, brute);
            Assert.Equal(brute, fast.FirstEntry(a, b, r));
            Assert.Equal(-1.0, exact.FirstEntry(a, b, r));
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

            var fastWrap = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100 };
            var exactWrap = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, ForceExactOracleForTests = true };
            Assert.True(fastWrap.Compute());
            Assert.True(exactWrap.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, fastWrap.Status);
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, exactWrap.Status);
            Assert.True(fastWrap.Result.IsClosed());
            Assert.Equal(HashMesh(exactWrap.Result), HashMesh(fastWrap.Result));
            Assert.Equal(exactWrap.Result.TriangleCount, fastWrap.Result.TriangleCount);

            // Reuse check: running Compute() a second time on the same instance gives the same bit-identical result
            string firstHash = HashMesh(fastWrap.Result);
            Assert.True(fastWrap.Compute());
            Assert.Equal(firstHash, HashMesh(fastWrap.Result));

            // Similarity.All() invariance: fast == exact in every frame, and every exact 2^k frame (Pow2Small, Pow2Large, etc.)
            // matches Identity bit for bit after inverting the exact similarity.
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
