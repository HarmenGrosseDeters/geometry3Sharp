using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, similarity-invariance, extreme-scale, subnormal, mixed-exponent, degenerate-input,
    /// and determinism tests for R37 (QuadraticFit2.FitCircle2 at UTM coordinates and extreme scales).
    /// </summary>
    public class QuadraticFit2R37Tests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static Vector2d[] CirclePoints(Vector2d center, double radius, int count, double startAngle = 0.0, double span = MathUtil.TwoPI)
        {
            Vector2d[] pts = new Vector2d[count];
            for (int i = 0; i < count; ++i) {
                double a = startAngle + (span * i) / count;
                pts[i] = center + radius * new Vector2d(Math.Cos(a), Math.Sin(a));
            }
            return pts;
        }

        [Fact]
        public void NoisyInputs_NearAndFar_PowerOfTwoScalesAreBitIdentical()
        {
            // dyadic coordinates, so that the scaled inputs are exact
            (string label, Vector2d[] pts, Vector2d center, double r)[] cases = {
                ("tri01", new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0), new Vector2d(0.0, 1.0) }, new Vector2d(0.5, 0.5), Math.Sqrt(0.5)),
                (
                    "noisy_full",
                    new[] {
                        new Vector2d(6.75, -2.25), new Vector2d(4.5, 1.5), new Vector2d(1.5, 2.5),
                        new Vector2d(-1.75, 1.75), new Vector2d(-3.25, -2.25), new Vector2d(-1.5, -6.5),
                        new Vector2d(1.5, -7.0), new Vector2d(4.75, -6.0)
                    }, new Vector2d(1.535, -2.28), 4.97
                ),
                (
                    "noisy_arc",
                    new[] {
                        new Vector2d(15.25, -20.0), new Vector2d(14.0, -17.0), new Vector2d(13.0, -15.75),
                        new Vector2d(10.0, -15.25), new Vector2d(7.25, -16.0)
                    }, new Vector2d(10.206, -20.15), 5.04
                ),
                ("far_x", new[] { new Vector2d(2047.0, 1.0), new Vector2d(2046.0, 0.0), new Vector2d(2048.0, 0.0), new Vector2d(2047.0, -0.75) }, new Vector2d(2047, 0.115), 0.943),
                ("far_y", new[] { new Vector2d(1.0, 2047.0), new Vector2d(0.0, 2046.0), new Vector2d(0.0, 2048.0), new Vector2d(-0.75, 2047.0) }, new Vector2d(0.115, 2047), 0.943),
            };
            foreach (var c in cases) {
                double err = QuadraticFit2.FitCircle2(c.pts, out Circle2d circle);
                Assert.True(circle.Center.Distance(c.center) < 0.05 && Math.Abs(circle.Radius - c.r) < 0.05, $"{c.label}: {circle.Center}, {circle.Radius}");
                foreach (int exp in new[] { -40, -17, -1, 1, 5, 17, 40 }) {
                    double k = Math.Pow(2, exp);
                    double errK = QuadraticFit2.FitCircle2(c.pts.Select(p => k * p).ToArray(), out Circle2d scaled);
                    Assert.True(Bits(err) == Bits(errK) && Bits(scaled.Radius) == Bits(k * circle.Radius) && Bits(scaled.Center.x) == Bits(k * circle.Center.x)
                        && Bits(scaled.Center.y) == Bits(k * circle.Center.y), $"{c.label} 2^{exp}");
                }
            }
        }

        [Fact]
        public void NoisyArcs_OfDifferentSizesAndPlaces_PowerOfTwoScalesAreBitIdentical()
        {
            Vector2d[] ptsAtMaxCoord = {
                new Vector2d(65536.0, 0.0),
                new Vector2d(61440.0, 4096.0),
                new Vector2d(57344.0, 6144.0),
                new Vector2d(53248.0, 4096.0),
                new Vector2d(49152.0, 1024.0)
            };
            double errMax1 = QuadraticFit2.FitCircle2(ptsAtMaxCoord, out Circle2d cMax1);
            double errMax2 = QuadraticFit2.FitCircle2(ptsAtMaxCoord.Select(p => 2.0 * p).ToArray(), out Circle2d cMax2);
            Assert.Equal(Bits(errMax1), Bits(errMax2));
            Assert.Equal(Bits(cMax1.Radius), Bits(cMax2.Radius * 0.5));
            Assert.Equal(Bits(cMax1.Center.x), Bits(cMax2.Center.x * 0.5));
            Assert.Equal(Bits(cMax1.Center.y), Bits(cMax2.Center.y * 0.5));

            double sMinExt = Math.Pow(2.0, -30);
            Vector2d[] ptsAtMinExt = ptsAtMaxCoord.Select(p => sMinExt * p).ToArray();
            double errMin1 = QuadraticFit2.FitCircle2(ptsAtMinExt, out Circle2d cMin1);
            double errMin2 = QuadraticFit2.FitCircle2(ptsAtMinExt.Select(p => 0.5 * p).ToArray(), out Circle2d cMin2);
            Assert.Equal(Bits(errMin1), Bits(errMin2));
            Assert.Equal(Bits(cMin1.Radius), Bits(cMin2.Radius * 2.0));
            Assert.Equal(Bits(cMin1.Center.x), Bits(cMin2.Center.x * 2.0));
            Assert.Equal(Bits(cMin1.Center.y), Bits(cMin2.Center.y * 2.0));

            Vector2d[] ptsOverRatio = {
                new Vector2d(10000.0, 0.0),
                new Vector2d(10000.5, 1.0),
                new Vector2d(10001.0, 1.25),
                new Vector2d(10001.5, 0.75),
                new Vector2d(10002.0, 0.0)
            };
            double errRat1 = QuadraticFit2.FitCircle2(ptsOverRatio, out Circle2d cRat1);
            double errRat2 = QuadraticFit2.FitCircle2(ptsOverRatio.Select(p => 1024.0 * p).ToArray(), out Circle2d cRat2);
            Assert.Equal(Bits(errRat1), Bits(errRat2));
            Assert.Equal(Bits(cRat1.Radius), Bits(cRat2.Radius / 1024.0));
            Assert.Equal(Bits(cRat1.Center.x), Bits(cRat2.Center.x / 1024.0));
            Assert.Equal(Bits(cRat1.Center.y), Bits(cRat2.Center.y / 1024.0));

            // an exact circle far from the origin
            Vector2d offCenter = new Vector2d(10000.0, 0.0);
            Vector2d[] offPts = CirclePoints(offCenter, 1.0, 8);
            double errOff = QuadraticFit2.FitCircle2(offPts, out Circle2d cOff);
            Assert.True(errOff >= 0.0 && errOff < 1e-12);
            Assert.True(cOff.Center.Distance(offCenter) < 1e-10);
            Assert.True(Math.Abs(cOff.Radius - 1.0) < 1e-10);
        }

        [Fact]
        public void AxisExponentSkew_KillsUnscaleBranchFlip()
        {
            // Circle of radius 1 centred at (2^52, 0) / (0, 2^52): normShiftX (resp. normShiftY) == 52 > 0,
            // where ULP at 2^52 is 1.0. In the correct >= 0 unscale branch, meanDx + ScaleB(localCenter.x, -52)
            // cancels to 0 before rescaling, giving center == 2^52 exactly; flipping >= 0 to < 0 (mutants Q5/Q12)
            // rounds q0 + meanDx to 2^52 first and then adds -1/3, shifting the center by -0.5.
            double ox = Math.Pow(2.0, 52);

            Vector2d[] ptsX = {
                new Vector2d(ox, -1.0),
                new Vector2d(ox + 1.0, 0.0),
                new Vector2d(ox, 1.0)
            };
            double errX = QuadraticFit2.FitCircle2(ptsX, out Circle2d cX);
            Assert.True(cX.Center.IsFinite && MathUtil.IsFinite(cX.Radius));
            Assert.True(errX >= 0.0 && errX < 1e-12);
            Assert.Equal(Bits(ox), Bits(cX.Center.x));
            Assert.True(Math.Abs(cX.Center.y) < 1e-12);
            Assert.True(Math.Abs(cX.Radius - 1.0) < 1e-12);

            Vector2d[] ptsY = {
                new Vector2d(-1.0, ox),
                new Vector2d(0.0, ox + 1.0),
                new Vector2d(1.0, ox)
            };
            double errY = QuadraticFit2.FitCircle2(ptsY, out Circle2d cY);
            Assert.True(cY.Center.IsFinite && MathUtil.IsFinite(cY.Radius));
            Assert.True(errY >= 0.0 && errY < 1e-12);
            Assert.Equal(Bits(ox), Bits(cY.Center.y));
            Assert.True(Math.Abs(cY.Center.x) < 1e-12);
            Assert.True(Math.Abs(cY.Radius - 1.0) < 1e-12);
        }

        [Fact]
        public void UtmCircle_FullAndSmallRadiusAndPartialArc_Accurate()
        {
            Vector2d utm = new Vector2d(500000.0, 5700000.0);

            // Audit case R37: radius 10 at (5e5, 5.7e6). Master gave radius ~3.7e6.
            Vector2d[] pts10 = CirclePoints(utm, 10.0, 8);
            double err10 = QuadraticFit2.FitCircle2(pts10, out Circle2d c10);
            Assert.True(c10.Center.IsFinite && MathUtil.IsFinite(c10.Radius));
            Assert.True(err10 >= 0.0 && err10 < 1e-12, $"UTM r=10 eigenvalue {err10:E2}");
            Assert.True(c10.Center.Distance(utm) < 1e-8, $"UTM r=10 center error {c10.Center.Distance(utm):E2}");
            Assert.True(Math.Abs(c10.Radius - 10.0) < 1e-8, $"UTM r=10 radius {c10.Radius}");

            // Tiny circle (radius 1e-3) at UTM: tests p0-relative centroid without offset cancellation.
            Vector2d[] ptsSmall = CirclePoints(utm, 1e-3, 16);
            double errSmall = QuadraticFit2.FitCircle2(ptsSmall, out Circle2d cSmall);
            Assert.True(cSmall.Center.IsFinite && MathUtil.IsFinite(cSmall.Radius));
            Assert.True(errSmall >= 0.0 && errSmall < 1e-12, $"UTM r=1e-3 eigenvalue {errSmall:E2}");
            Assert.True(cSmall.Center.Distance(utm) < 1e-7, $"UTM r=1e-3 center error {cSmall.Center.Distance(utm):E2}");
            Assert.True(Math.Abs(cSmall.Radius - 1e-3) < 1e-7, $"UTM r=1e-3 radius {cSmall.Radius}");

            // Asymmetric 90-degree arc at UTM: exercises coupled off-diagonal terms in the 4x4 matrix.
            Vector2d[] ptsArc = CirclePoints(utm, 10.0, 8, 0.25, MathUtil.HalfPI);
            double errArc = QuadraticFit2.FitCircle2(ptsArc, out Circle2d cArc);
            Assert.True(cArc.Center.IsFinite && MathUtil.IsFinite(cArc.Radius));
            Assert.True(errArc >= 0.0 && errArc < 1e-12, $"UTM arc eigenvalue {errArc:E2}");
            Assert.True(cArc.Center.Distance(utm) < 1e-6, $"UTM arc center error {cArc.Center.Distance(utm):E2}");
            Assert.True(Math.Abs(cArc.Radius - 10.0) < 1e-6, $"UTM arc radius {cArc.Radius}");

            // shallow arcs that touch an axis: negative normShift in X and in Y
            double halfChord = 1e5;
            double rShallow = 1e7;
            double sagitta = rShallow - Math.Sqrt(rShallow * rShallow - halfChord * halfChord);
            Vector2d[] shallowX = {
                new Vector2d(sagitta, -halfChord),
                new Vector2d(0.0, 0.0),
                new Vector2d(sagitta, halfChord)
            };
            double errSX = QuadraticFit2.FitCircle2(shallowX, out Circle2d cSX);
            Assert.True(errSX >= 0.0 && errSX < 1e-12);
            Assert.True(cSX.Center.Distance(new Vector2d(rShallow, 0.0)) < 1e-4);
            Assert.True(Math.Abs(cSX.Radius - rShallow) < 1e-4);

            Vector2d[] shallowY = shallowX.Select(p => new Vector2d(p.y, p.x)).ToArray();
            double errSY = QuadraticFit2.FitCircle2(shallowY, out Circle2d cSY);
            Assert.True(errSY >= 0.0 && errSY < 1e-12);
            Assert.True(cSY.Center.Distance(new Vector2d(0.0, rShallow)) < 1e-4);
            Assert.True(Math.Abs(cSY.Radius - rShallow) < 1e-4);
        }

        [Fact]
        public void ExtremePowerOfTwoScales_BitExact()
        {
            // an asymmetric noisy arc far from the origin
            Vector2d offCenter = new Vector2d(10000.0, -20000.0);
            double baseRadius = 3.0;
            Vector2d[] offPts = CirclePoints(offCenter, baseRadius, 9, 0.1, Math.PI * 0.75);
            for (int i = 0; i < offPts.Length; ++i)
                offPts[i] += ((i % 2 == 0) ? 0.01 : -0.01) * new Vector2d(Math.Cos(i), Math.Sin(i));

            double refErr = QuadraticFit2.FitCircle2(offPts, out Circle2d refCircle);
            Assert.True(refCircle.Center.IsFinite && MathUtil.IsFinite(refCircle.Radius));
            Assert.True(refErr > 0.0 && refErr < 1e-2);

            foreach (int exp in new[] { -500, -200, -56, -24, -14, 14, 24, 56, 200, 500 }) {
                double s = Math.Pow(2.0, exp);
                Vector2d[] scaled = offPts.Select(p => s * p).ToArray();
                double err = QuadraticFit2.FitCircle2(scaled, out Circle2d c);

                Assert.True(c.Center.IsFinite && MathUtil.IsFinite(c.Radius), $"2^{exp}: non-finite");
                Assert.Equal(Bits(refErr), Bits(err));
                Assert.Equal(Bits(refCircle.Radius), Bits(c.Radius / s));
                Assert.Equal(Bits(refCircle.Center.x), Bits(c.Center.x / s));
                Assert.Equal(Bits(refCircle.Center.y), Bits(c.Center.y / s));
            }

            // and one near the origin
            Vector2d nearCenter = new Vector2d(1.25, -2.5);
            Vector2d[] nearPts = CirclePoints(nearCenter, baseRadius, 9, 0.1, Math.PI * 0.75);
            for (int i = 0; i < nearPts.Length; ++i)
                nearPts[i] += ((i % 2 == 0) ? 0.01 : -0.01) * new Vector2d(Math.Cos(i), Math.Sin(i));

            double sRef = Math.Pow(2.0, 20);
            double nearRefErr = QuadraticFit2.FitCircle2(nearPts.Select(p => sRef * p).ToArray(), out Circle2d nearRef);
            foreach (int exp in new[] { -500, -200, -56, -24, -20, -3, 0, 3, 24, 56, 200, 500 }) {
                double s = Math.Pow(2.0, exp);
                double err = QuadraticFit2.FitCircle2(nearPts.Select(p => s * p).ToArray(), out Circle2d c);
                double relScale = Math.Pow(2.0, 20 - exp);

                Assert.True(c.Center.IsFinite && MathUtil.IsFinite(c.Radius), $"near 2^{exp}: non-finite");
                Assert.Equal(Bits(nearRefErr), Bits(err));
                Assert.Equal(Bits(nearRef.Radius), Bits(c.Radius * relScale));
                Assert.Equal(Bits(nearRef.Center.x), Bits(c.Center.x * relScale));
                Assert.Equal(Bits(nearRef.Center.y), Bits(c.Center.y * relScale));
            }
        }

        [Fact]
        public void NearMaxValueAndSubnormalCoordinates_DoNotOverflowOrUnderflow()
        {
            // Near double.MaxValue (~2^1020), including all-negative quadrant (kills dropping Math.Abs on X/Y).
            double big = Math.Pow(2.0, 1020);
            foreach (Vector2d bigCenter in new[] { new Vector2d(0.25 * big, -0.5 * big), new Vector2d(-0.75 * big, -0.75 * big) }) {
                double bigR = 0.25 * big;
                Vector2d[] bigPts = CirclePoints(bigCenter, bigR, 8);
                double bigErr = QuadraticFit2.FitCircle2(bigPts, out Circle2d cBig);
                Assert.True(cBig.Center.IsFinite && MathUtil.IsFinite(cBig.Radius));
                Assert.True(bigErr >= 0.0 && bigErr < 1e-12);
                Assert.True(cBig.Center.Distance(bigCenter) / bigR < 1e-12);
                Assert.True(Math.Abs(cBig.Radius - bigR) / bigR < 1e-12);
            }

            // Near double min-normal (2^-1020) and genuinely subnormal coordinates (2^-1050 < 2^-1022).
            foreach (double tiny in new[] { Math.Pow(2.0, -1020), Math.Pow(2.0, -1050) }) {
                Vector2d tinyCenter = new Vector2d(0.5 * tiny, -0.25 * tiny);
                double tinyR = tiny;
                Vector2d[] tinyPts = CirclePoints(tinyCenter, tinyR, 8);
                double tinyErr = QuadraticFit2.FitCircle2(tinyPts, out Circle2d cTiny);
                Assert.True(cTiny.Center.IsFinite && MathUtil.IsFinite(cTiny.Radius));
                Assert.True(tinyErr >= 0.0 && tinyErr < 1e-12);
                Assert.True(cTiny.Center.Distance(tinyCenter) / tinyR < 1e-6);
                Assert.True(Math.Abs(cTiny.Radius - tinyR) / tinyR < 1e-6);
            }

            // Partial arc near double.MaxValue whose true center (2.2 * 2^1023 > double.MaxValue) overflows
            // while its radius (0.6 * 2^1023) and all sample points stay finite: kills dropping !center.IsFinite.
            double maxPow = Math.Pow(2.0, 1023);
            double arcR = 0.6 * maxPow;
            Vector2d[] overflowCenterArc = Enumerable.Range(0, 8).Select(i => {
                double a = 0.75 * Math.PI + (0.5 * Math.PI * i) / 7.0;
                return new Vector2d((2.2 + 0.6 * Math.Cos(a)) * maxPow, 0.6 * Math.Sin(a) * maxPow);
            }).ToArray();
            Assert.True(overflowCenterArc.All(p => p.IsFinite));
            Assert.True(MathUtil.IsFinite(arcR));
            double errOv = QuadraticFit2.FitCircle2(overflowCenterArc, out Circle2d cOv);
            Assert.Equal(double.MaxValue, errOv);
            Assert.Equal(Vector2d.Zero, cOv.Center);
            Assert.Equal(0.0, cOv.Radius);

            // Partial arc near double.MaxValue whose true center (-0.5 * 2^1023, 0) is finite while its radius
            // (2.2 * 2^1023 > double.MaxValue) overflows to +Inf: kills dropping !MathUtil.IsFinite(r).
            Vector2d[] overflowRadiusArc = Enumerable.Range(0, 8).Select(i => {
                double a = -0.2 * Math.PI + (0.4 * Math.PI * i) / 7.0;
                return new Vector2d((-0.5 + 2.2 * Math.Cos(a)) * maxPow, 2.2 * Math.Sin(a) * maxPow);
            }).ToArray();
            Assert.True(overflowRadiusArc.All(p => p.IsFinite));
            double errOvR = QuadraticFit2.FitCircle2(overflowRadiusArc, out Circle2d cOvR);
            Assert.Equal(double.MaxValue, errOvR);
            Assert.Equal(Vector2d.Zero, cOvR.Center);
            Assert.Equal(0.0, cOvR.Radius);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_ExactArc_Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d baseCenter = new Vector2d(1.5, -2.25);
            double baseRadius = 3.0;
            Vector2d[] basePts = CirclePoints(baseCenter, baseRadius, 8, 0.2, Math.PI * 1.25);

            double refErr = QuadraticFit2.FitCircle2(basePts, out Circle2d refCircle);
            Vector2d[] moved = basePts.Select(s.Apply2d).ToArray();
            double err = QuadraticFit2.FitCircle2(moved, out Circle2d c);

            Assert.True(c.Center.IsFinite && MathUtil.IsFinite(c.Radius), $"{name}: non-finite");
            Assert.True(MathUtil.IsFinite(err) && err >= 0.0 && refErr >= 0.0, $"{name}: bad err {err}");

            Vector2d mappedCenter = s.Apply2d(refCircle.Center);
            double mappedRadius = refCircle.Radius * s.Scale;
            double tol = 1e-8 * mappedRadius + 32.0 * s.Scale * s.Resolution(5.0);
            Assert.True(c.Center.Distance(mappedCenter) <= tol, $"{name}: center err {c.Center.Distance(mappedCenter):E2} > {tol:E2}");
            Assert.True(Math.Abs(c.Radius - mappedRadius) <= tol, $"{name}: radius err {Math.Abs(c.Radius - mappedRadius):E2} > {tol:E2}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_NoisyArc_FiniteAndConsistent(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d baseCenter = new Vector2d(1.5, -2.25);
            double baseRadius = 3.0;
            Vector2d[] basePts = CirclePoints(baseCenter, baseRadius, 9, 0.15, Math.PI * 1.25);
            for (int i = 0; i < basePts.Length; ++i)
                basePts[i] += ((i % 2 == 0) ? 0.02 : -0.02) * new Vector2d(Math.Cos(i), Math.Sin(i));

            double refErr = QuadraticFit2.FitCircle2(basePts, out Circle2d refCircle);
            Vector2d[] moved = basePts.Select(s.Apply2d).ToArray();
            double err = QuadraticFit2.FitCircle2(moved, out Circle2d c);

            Assert.True(c.Center.IsFinite && MathUtil.IsFinite(c.Radius), $"{name}: non-finite");
            Assert.True(MathUtil.IsFinite(err) && err > 0.0 && refErr > 0.0, $"{name}: bad err {err}");

            Vector2d mappedCenter = s.Apply2d(refCircle.Center);
            double mappedRadius = refCircle.Radius * s.Scale;
            // (a scale that is no power of two changes the ||C'|| = 1 weighting on noisy data)
            double tol = 0.05 * mappedRadius + 64.0 * s.Scale * s.Resolution(5.0);
            Assert.True(c.Center.Distance(mappedCenter) <= tol, $"{name}: noisy center err {c.Center.Distance(mappedCenter):E2} > {tol:E2}");
            Assert.True(Math.Abs(c.Radius - mappedRadius) <= tol, $"{name}: noisy radius err {Math.Abs(c.Radius - mappedRadius):E2} > {tol:E2}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_NoisyArcFarAway_BitExactOnPow2AndConsistent(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d baseCenter = new Vector2d(10000.0, -20000.0);
            double baseRadius = 3.0;
            Vector2d[] basePts = CirclePoints(baseCenter, baseRadius, 9, 0.15, Math.PI * 1.25);
            for (int i = 0; i < basePts.Length; ++i)
                basePts[i] += ((i % 2 == 0) ? 0.02 : -0.02) * new Vector2d(Math.Cos(i), Math.Sin(i));

            double refErr = QuadraticFit2.FitCircle2(basePts, out Circle2d refCircle);
            Vector2d[] moved = basePts.Select(s.Apply2d).ToArray();
            double err = QuadraticFit2.FitCircle2(moved, out Circle2d c);

            Assert.True(c.Center.IsFinite && MathUtil.IsFinite(c.Radius), $"{name}: non-finite");
            Assert.True(MathUtil.IsFinite(err) && err > 0.0, $"{name}: bad err {err}");

            Vector2d mappedCenter = s.Apply2d(refCircle.Center);
            double mappedRadius = refCircle.Radius * s.Scale;
            if (s.IsExact && s.Translation == Vector3d.Zero && s.Rotation.Equals(Matrix3d.Identity)) {
                Assert.Equal(Bits(refErr), Bits(err));
                Assert.Equal(Bits(mappedRadius), Bits(c.Radius));
                Assert.Equal(Bits(mappedCenter.x), Bits(c.Center.x));
                Assert.Equal(Bits(mappedCenter.y), Bits(c.Center.y));
            } else {
                double tol = 0.05 * mappedRadius + 64.0 * s.Scale * s.Resolution(25000.0);
                Assert.True(c.Center.Distance(mappedCenter) <= tol, $"{name}: far noisy center err {c.Center.Distance(mappedCenter):E2} > {tol:E2}");
                Assert.True(Math.Abs(c.Radius - mappedRadius) <= tol, $"{name}: far noisy radius err {Math.Abs(c.Radius - mappedRadius):E2} > {tol:E2}");
            }
        }

        [Fact]
        public void CollinearMixedExponentAndDegenerateInputs_HandledCleanly()
        {
            // Null preserves upstream NullReferenceException.
            Assert.Throws<NullReferenceException>(() => QuadraticFit2.FitCircle2(null, out _));

            // Empty array -> failure sentinel.
            double errEmpty = QuadraticFit2.FitCircle2(Array.Empty<Vector2d>(), out Circle2d cEmpty);
            Assert.Equal(double.MaxValue, errEmpty);
            Assert.Equal(Vector2d.Zero, cEmpty.Center);
            Assert.Equal(0.0, cEmpty.Radius);

            // Non-finite inputs (both multi-point and single-point) -> failure sentinel (never throws FloorLog2 or returns 0).
            foreach (Vector2d bad in new[] {
                new Vector2d(double.NaN, 0),
                new Vector2d(0, double.PositiveInfinity),
                new Vector2d(double.NegativeInfinity, 1)
            }) {
                Vector2d[] pts = { new Vector2d(0, 0), new Vector2d(1, 0), bad, new Vector2d(0, 1) };
                double errBad = QuadraticFit2.FitCircle2(pts, out Circle2d cBad);
                Assert.Equal(double.MaxValue, errBad);
                Assert.Equal(Vector2d.Zero, cBad.Center);
                Assert.Equal(0.0, cBad.Radius);

                double errSingleBad = QuadraticFit2.FitCircle2(new[] { bad }, out Circle2d cSingleBad);
                Assert.Equal(double.MaxValue, errSingleBad);
                Assert.Equal(Vector2d.Zero, cSingleBad.Center);
                Assert.Equal(0.0, cSingleBad.Radius);
            }

            // All-zero points (including -0.0) -> zero-radius circle at origin, error 0.
            double errZero = QuadraticFit2.FitCircle2(new[] { new Vector2d(-0.0, 0.0), Vector2d.Zero, new Vector2d(0.0, -0.0) }, out Circle2d cZero);
            Assert.Equal(0.0, errZero);
            Assert.Equal(Vector2d.Zero, cZero.Center);
            Assert.Equal(0.0, cZero.Radius);

            // Non-zero coincident points (including non-power-of-two decimals like 0.3) -> (p0, 0), error 0.
            Vector2d pt = new Vector2d(0.3, 0.3);
            double errSame = QuadraticFit2.FitCircle2(new[] { pt, pt, pt }, out Circle2d cSame);
            Assert.Equal(0.0, errSame);
            Assert.Equal(pt, cSame.Center);
            Assert.Equal(0.0, cSame.Radius);

            // Single point -> (p0, 0), error 0.
            Vector2d single = new Vector2d(500000.0, 5700000.0);
            double errSingle = QuadraticFit2.FitCircle2(new[] { single }, out Circle2d cSingle);
            Assert.Equal(0.0, errSingle);
            Assert.Equal(single, cSingle.Center);
            Assert.Equal(0.0, cSingle.Radius);

            // Two distinct points at origin and UTM: underdetermined (1D line or diameter circle); must be finite and consistent.
            foreach (Vector2d[] pair in new[] {
                new[] { new Vector2d(0, 0), new Vector2d(2, 0) },
                new[] { new Vector2d(500000, 5700000), new Vector2d(500010, 5700000) }
            }) {
                double errPair = QuadraticFit2.FitCircle2(pair, out Circle2d cPair);
                Assert.True(cPair.Center.IsFinite && MathUtil.IsFinite(cPair.Radius));
                Assert.True(MathUtil.IsFinite(errPair) && errPair >= 0.0);
                if (errPair < 1e-12) {
                    foreach (Vector2d p in pair)
                        Assert.True(Math.Abs(cPair.Center.Distance(p) - cPair.Radius) < 1e-8 * Math.Max(1.0, cPair.Radius));
                }
            }

            // Negative-axis collinear lines:
            // kill dropping Math.Abs(p.x) or Math.Abs(p.y).
            foreach (Vector2d[] negLine in new[] {
                new[] { new Vector2d(-1e5, 0), new Vector2d(-1e5 - 1, 0), new Vector2d(-1e5 - 2, 0) },
                new[] { new Vector2d(0, -1e5), new Vector2d(0, -1e5 - 1), new Vector2d(0, -1e5 - 2) }
            }) {
                double errNeg = QuadraticFit2.FitCircle2(negLine, out Circle2d cNeg);
                Assert.Equal(double.MaxValue, errNeg);
                Assert.Equal(Vector2d.Zero, cNeg.Center);
                Assert.Equal(0.0, cNeg.Radius);
            }

            // Mixed-exponent collinear points (extent / maxCoord < 2^-538 and even < 2^-1075):
            // must be recognized as collinear (double.MaxValue), never underflow to coincident (error 0).
            foreach (Vector2d[] mixedCol in new[] {
                new[] { new Vector2d(1e165, 0), new Vector2d(1e165, 1), new Vector2d(1e165, 2), new Vector2d(1e165, 3) },
                new[] { new Vector2d(1e200, 0), new Vector2d(1e200, 1e30), new Vector2d(1e200, 2e30), new Vector2d(1e200, 3e30) },
                new[] { new Vector2d(1e300, 0), new Vector2d(1e300, 1e-300), new Vector2d(1e300, 2e-300) },
                new[] { new Vector2d(0, 1e300), new Vector2d(1e-300, 1e300), new Vector2d(2e-300, 1e300) }
            }) {
                double errMix = QuadraticFit2.FitCircle2(mixedCol, out Circle2d cMix);
                Assert.Equal(double.MaxValue, errMix);
                Assert.Equal(Vector2d.Zero, cMix.Center);
                Assert.Equal(0.0, cMix.Radius);
            }

            // Collinear & near-collinear at UTM and extreme power-of-two scales preserve R52 failure sentinel.
            Vector2d utm = new Vector2d(500000.0, 5700000.0);
            Vector2d[] utmCol = { utm, utm + new Vector2d(1, 0), utm + new Vector2d(2, 0), utm + new Vector2d(3, 0) };
            Assert.Equal(double.MaxValue, QuadraticFit2.FitCircle2(utmCol, out Circle2d cUtmCol));
            Assert.Equal(Vector2d.Zero, cUtmCol.Center);
            Assert.Equal(0.0, cUtmCol.Radius);

            foreach (int exp in new[] { -500, 500 }) {
                double s = Math.Pow(2.0, exp);
                Vector2d[] nearCol = {
                    new Vector2d(0, 0),
                    new Vector2d(s, s * 1e-200),
                    new Vector2d(2 * s, 0),
                    new Vector2d(3 * s, 0)
                };
                Assert.Equal(double.MaxValue, QuadraticFit2.FitCircle2(nearCol, out Circle2d cNear));
                Assert.Equal(Vector2d.Zero, cNear.Center);
                Assert.Equal(0.0, cNear.Radius);
            }
        }

        [Fact]
        public void RepeatedCalls_AreBitIdentical()
        {
            Vector2d[] pts = CirclePoints(new Vector2d(500000.0, 5700000.0), 10.0, 12, 0.3, Math.PI * 1.5);
            double err1 = QuadraticFit2.FitCircle2(pts, out Circle2d c1);
            double err2 = QuadraticFit2.FitCircle2(pts, out Circle2d c2);
            Assert.Equal(Bits(err1), Bits(err2));
            Assert.Equal(Bits(c1.Center.x), Bits(c2.Center.x));
            Assert.Equal(Bits(c1.Center.y), Bits(c2.Center.y));
            Assert.Equal(Bits(c1.Radius), Bits(c2.Radius));
        }
    }
}
