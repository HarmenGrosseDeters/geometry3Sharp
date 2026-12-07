using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, scale-invariance, and mutant-killing tests for R44 (BiArcFit2 absolute thresholds).
    /// </summary>
    public class BiArcFit2ScaleTests
    {
        static IEnumerable<(string name, Vector2d p1, Vector2d t1, Vector2d p2, Vector2d t2)> Configurations()
        {
            yield return ("arch", Vector2d.Zero, Vector2d.AxisY, Vector2d.AxisX, -Vector2d.AxisY);
            yield return ("s-curve", Vector2d.Zero, new Vector2d(1, 0.5).Normalized, new Vector2d(1.5, 0.7), new Vector2d(0.4, 1).Normalized);
            yield return ("semicircles", Vector2d.Zero, Vector2d.AxisY, new Vector2d(4, 0), Vector2d.AxisY);
            yield return ("collinear-equal-tangents", Vector2d.Zero, Vector2d.AxisX, Vector2d.AxisX, Vector2d.AxisX);
            yield return ("asymmetric", Vector2d.Zero, new Vector2d(0.3, 1).Normalized, new Vector2d(1.2, -0.4), new Vector2d(1, -0.2).Normalized);
        }

        static Vector2d[] SampleBoth(BiArcFit2 fit)
        {
            double[] ts = { 0.0, 0.25, 0.5, 0.75, 1.0 };
            return ts.SelectMany(t => new[] { fit.Curve1.SampleT(t), fit.Curve2.SampleT(t) }).ToArray();
        }

        [Theory]
        [InlineData(-14)]
        [InlineData(-30)]
        [InlineData(-60)]
        [InlineData(20)]
        [InlineData(40)]
        public void Fit_PowerOfTwoScales_BitIdenticalAcrossAllConfigurations(int exp)
        {
            double s = Math.Pow(2, exp);
            foreach (var (name, p1, t1, p2, t2) in Configurations()) {
                var r = new BiArcFit2(p1, t1, p2, t2);
                var f = new BiArcFit2(s * p1, t1, s * p2, t2);

                Assert.Equal(r.Arc1IsSegment, f.Arc1IsSegment);
                Assert.Equal(r.Arc2IsSegment, f.Arc2IsSegment);
                Assert.Equal(double.IsPositiveInfinity(r.FitD1), double.IsPositiveInfinity(f.FitD1));
                if (!double.IsPositiveInfinity(r.FitD1)) {
                    Assert.Equal(r.FitD1 * s, f.FitD1);
                    Assert.Equal(r.FitD2 * s, f.FitD2);
                }
                if (!r.Arc1IsSegment) {
                    Assert.Equal(r.Arc1.Center * s, f.Arc1.Center);
                    Assert.Equal(r.Arc1.Radius * s, f.Arc1.Radius);
                    Assert.Equal(r.Arc1.IsReversed, f.Arc1.IsReversed);
                    Assert.Equal(r.Arc1.AngleStartDeg, f.Arc1.AngleStartDeg);
                    Assert.Equal(r.Arc1.AngleEndDeg, f.Arc1.AngleEndDeg);
                }
                if (!r.Arc2IsSegment) {
                    Assert.Equal(r.Arc2.Center * s, f.Arc2.Center);
                    Assert.Equal(r.Arc2.Radius * s, f.Arc2.Radius);
                    Assert.Equal(r.Arc2.IsReversed, f.Arc2.IsReversed);
                    Assert.Equal(r.Arc2.AngleStartDeg, f.Arc2.AngleStartDeg);
                    Assert.Equal(r.Arc2.AngleEndDeg, f.Arc2.AngleEndDeg);
                }
                Vector2d[] rs = SampleBoth(r);
                Vector2d[] fs = SampleBoth(f);
                for (int i = 0; i < rs.Length; ++i) {
                    // For collinear straight segments at 2^-60, Segment2d.Normalize() zeroes Direction below 2.2e-16;
                    // arcs remain bit-exact at all power-of-two scales.
                    if (exp <= -53 && r.Arc1IsSegment && r.Arc2IsSegment)
                        continue;
                    Assert.True(rs[i] * s == fs[i], $"{name} @ 2^{exp} sample {i}: {rs[i] * s} vs {fs[i]}");
                }
            }
        }

        [Fact]
        public void Fit_CollinearEqualTangents_AtScale2eMinus30_RemainsStraightSegmentsNotSemicircles()
        {
            // Kills reverting perpT1 to absolute Epsilon: at scale 2^-30, v.Dot(t1) = 2^-30 < 1e-8
            // would falsely trigger the two-semicircles branch instead of straight segments.
            double s = Math.Pow(2, -30);
            var fit = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, new Vector2d(s, 0), Vector2d.AxisX);
            Assert.True(fit.Arc1IsSegment);
            Assert.True(fit.Arc2IsSegment);
            Assert.False(double.IsPositiveInfinity(fit.FitD1));
            Assert.Equal(0.25 * s, fit.FitD1);
        }

        [Fact]
        public void Fit_CurvedArch_AtScale2eMinus30_StaysArcsWithCorrectEndpoints()
        {
            // Kills reverting chordDotN1 in SetArcFromEdge to absolute Epsilon (which collapsed arcs into segments)
            // and reverting get_arc orientation check to absolute ZeroTolerance (which left arcs reversed).
            double s = Math.Pow(2, -30);
            var p1 = Vector2d.Zero;
            var p2 = new Vector2d(s, 0);
            var fit = new BiArcFit2(p1, Vector2d.AxisY, p2, -Vector2d.AxisY);

            Assert.False(fit.Arc1IsSegment);
            Assert.False(fit.Arc2IsSegment);
            Assert.True(fit.Curve1.SampleT(0.0).Distance(p1) <= 1e-12 * s);
            Assert.True(fit.Curve2.SampleT(1.0).Distance(p2) <= 1e-12 * s);
            Assert.True(fit.Curve1.SampleT(1.0).Distance(fit.Curve2.SampleT(0.0)) <= 1e-12 * s);
            // Midpoint of arch sits at y = 0.5*s (not on the chord y = 0).
            Assert.True(fit.Curve1.SampleT(1.0).y > 0.4 * s);
        }

        [Theory]
        [InlineData(-14)]
        [InlineData(-30)]
        [InlineData(-60)]
        [InlineData(20)]
        public void FitWithExplicitD1_PowerOfTwoScales_BitIdenticalAndDoesNotFalseTriggerSemicircle(int exp)
        {
            // Kills reverting denominator check in Fit(double d1) to absolute ZeroTolerancef:
            // at scale 2^-30, denominator ~ 1e-9 < 1e-6 would falsely set FitD2 = +Inf.
            double s = Math.Pow(2, exp);
            var p1 = Vector2d.Zero;
            var t1 = new Vector2d(1, 0.3).Normalized;
            var p2 = new Vector2d(1.2, 0.8);
            var t2 = new Vector2d(0.2, 1).Normalized;
            double d1 = 0.4;

            var r = new BiArcFit2(p1, t1, p2, t2, d1);
            var f = new BiArcFit2(s * p1, t1, s * p2, t2, s * d1);

            Assert.False(double.IsPositiveInfinity(r.FitD2));
            Assert.False(double.IsPositiveInfinity(f.FitD2));
            Assert.Equal(r.FitD1 * s, f.FitD1);
            Assert.Equal(r.FitD2 * s, f.FitD2);
            Assert.Equal(r.Arc1IsSegment, f.Arc1IsSegment);
            Assert.Equal(r.Arc2IsSegment, f.Arc2IsSegment);
            Assert.Equal(r.Arc1.Center * s, f.Arc1.Center);
            Assert.Equal(r.Arc1.Radius * s, f.Arc1.Radius);
            Assert.Equal(r.Arc1.IsReversed, f.Arc1.IsReversed);
            Assert.Equal(r.Arc2.Center * s, f.Arc2.Center);
            Assert.Equal(r.Arc2.Radius * s, f.Arc2.Radius);
            Assert.Equal(r.Arc2.IsReversed, f.Arc2.IsReversed);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Fit_AllSimilarities2D_PreservesEndpointsJointAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d p1 = Vector2d.Zero;
            Vector2d t1 = Vector2d.AxisY;
            Vector2d p2 = Vector2d.AxisX;
            Vector2d t2 = -Vector2d.AxisY;

            var reference = new BiArcFit2(p1, t1, p2, t2);
            Vector2d rot(Vector2d v) {
                if (s.IsExact) return v;
                Vector3d d = s.ApplyDirection(new Vector3d(v.x, v.y, 0));
                return new Vector2d(d.x, d.y).Normalized;
            }
            var fit = new BiArcFit2(s.Apply2d(p1), rot(t1), s.Apply2d(p2), rot(t2));

            Assert.False(fit.Arc1IsSegment);
            Assert.False(fit.Arc2IsSegment);

            Vector2d[] refSamples = SampleBoth(reference);
            Vector2d[] gotSamples = SampleBoth(fit);
            if (s.IsExact) {
                for (int i = 0; i < refSamples.Length; ++i)
                    Assert.Equal(s.Apply2d(refSamples[i]), gotSamples[i]);
            } else {
                double tol = s.Scale * 1e-6 + 16 * s.Scale * s.Resolution(2);
                for (int i = 0; i < refSamples.Length; ++i)
                    Assert.True(gotSamples[i].Distance(s.Apply2d(refSamples[i])) <= tol, $"{name} sample {i}");
            }
        }

        [Fact]
        public void Fit_Scale1_MatchesGoldenOriginMasterValuesBitForBit()
        {
            // Golden values captured verbatim from upstream 1.0.324 (origin/master) at scale 1.
            var arch = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, Vector2d.AxisX, -Vector2d.AxisY);
            Assert.False(arch.Arc1IsSegment);
            Assert.False(arch.Arc2IsSegment);
            Assert.Equal(0.5, arch.FitD1);
            Assert.Equal(0.5, arch.FitD2);
            Assert.Equal(new Vector2d(0.5, 0.0), arch.Arc1.Center);
            Assert.Equal(0.5, arch.Arc1.Radius);
            Assert.True(arch.Arc1.IsReversed);
            Assert.Equal(90.0, arch.Arc1.AngleStartDeg);
            Assert.Equal(180.0, arch.Arc1.AngleEndDeg);
            Assert.Equal(new Vector2d(0.5, 0.0), arch.Arc2.Center);
            Assert.Equal(0.5, arch.Arc2.Radius);
            Assert.True(arch.Arc2.IsReversed);
            Assert.Equal(0.0, arch.Arc2.AngleStartDeg);
            Assert.Equal(90.0, arch.Arc2.AngleEndDeg);

            var scurve = new BiArcFit2(Vector2d.Zero, new Vector2d(1, 0.5).Normalized, new Vector2d(1.5, 0.7), new Vector2d(0.4, 1).Normalized);
            Assert.False(scurve.Arc1IsSegment);
            Assert.False(scurve.Arc2IsSegment);
            Assert.Equal(0.46005339542157414, scurve.FitD1);
            Assert.Equal(0.46005339542157414, scurve.FitD2);
            Assert.Equal(new Vector2d(1.0399116664390695, -2.079823332878139), scurve.Arc1.Center);
            Assert.Equal(2.325313176752846, scurve.Arc1.Radius);
            Assert.True(scurve.Arc1.IsReversed);
            Assert.Equal(94.18264543003951, scurve.Arc1.AngleStartDeg, 12);
            Assert.Equal(116.56505117707799, scurve.Arc1.AngleEndDeg, 12);
            Assert.Equal(new Vector2d(0.816630550110557, 0.9733477799557773), scurve.Arc2.Center);
            Assert.Equal(0.736011422363099, scurve.Arc2.Radius);
            Assert.False(scurve.Arc2.IsReversed);
            Assert.Equal(-85.81735456996051, scurve.Arc2.AngleStartDeg, 12);
            Assert.Equal(-21.80140948635182, scurve.Arc2.AngleEndDeg, 12);

            var semis = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, new Vector2d(4, 0), Vector2d.AxisY);
            Assert.False(semis.Arc1IsSegment);
            Assert.False(semis.Arc2IsSegment);
            Assert.True(double.IsPositiveInfinity(semis.FitD1));
            Assert.True(double.IsPositiveInfinity(semis.FitD2));
            Assert.Equal(new Vector2d(1.0, 0.0), semis.Arc1.Center);
            Assert.Equal(1.0, semis.Arc1.Radius);
            Assert.True(semis.Arc1.IsReversed);
            Assert.Equal(0.0, semis.Arc1.AngleStartDeg);
            Assert.Equal(180.0, semis.Arc1.AngleEndDeg);
            Assert.Equal(new Vector2d(3.0, 0.0), semis.Arc2.Center);
            Assert.Equal(1.0, semis.Arc2.Radius);
            Assert.False(semis.Arc2.IsReversed);
            Assert.Equal(180.0, semis.Arc2.AngleStartDeg);
            Assert.Equal(360.0, semis.Arc2.AngleEndDeg);

            var col = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, Vector2d.AxisX, Vector2d.AxisX);
            Assert.True(col.Arc1IsSegment);
            Assert.True(col.Arc2IsSegment);
            Assert.Equal(0.25, col.FitD1);
            Assert.Equal(0.25, col.FitD2);

            var asym = new BiArcFit2(Vector2d.Zero, new Vector2d(0.3, 1).Normalized, new Vector2d(1.2, -0.4), new Vector2d(1, -0.2).Normalized);
            Assert.False(asym.Arc1IsSegment);
            Assert.False(asym.Arc2IsSegment);
            Assert.Equal(0.48342681973897156, asym.FitD1);
            Assert.Equal(0.48342681973897156, asym.FitD2);
            Assert.Equal(new Vector2d(0.23636167830775992, -0.07090850349232798), asym.Arc1.Center);
            Assert.Equal(0.24676883684935277, asym.Arc1.Radius);
            Assert.True(asym.Arc1.IsReversed);
            Assert.Equal(37.38551390177136, asym.Arc1.AngleStartDeg, 12);
            Assert.Equal(163.30075576600638, asym.Arc1.AngleEndDeg, 12);
            Assert.Equal(new Vector2d(1.451534981938698, 0.8576749096934905), asym.Arc2.Center);
            Assert.Equal(1.2825817812566305, asym.Arc2.Radius);
            Assert.False(asym.Arc2.IsReversed);
            Assert.Equal(-142.61448609822864, asym.Arc2.AngleStartDeg, 12);
            Assert.Equal(-101.30993247402021, asym.Arc2.AngleEndDeg, 12);
        }

        static void AssertArcMatches(Arc2d actual, Vector2d center, double radius, bool isReversed, double startDeg, double endDeg, bool exactStart = false, bool exactEnd = false)
        {
            Assert.Equal(center, actual.Center);
            Assert.Equal(radius, actual.Radius);
            Assert.Equal(isReversed, actual.IsReversed);
            if (exactStart)
                Assert.Equal(startDeg, actual.AngleStartDeg);
            else
                Assert.Equal(startDeg, actual.AngleStartDeg, 12);
            if (exactEnd)
                Assert.Equal(endDeg, actual.AngleEndDeg);
            else
                Assert.Equal(endDeg, actual.AngleEndDeg, 12);
        }

        [Fact]
        public void Fit_ModerateScaleAndNonUnitTangents_MatchesOriginMasterBitForBit()
        {
            // Golden values captured verbatim from an origin/master build (upstream 1.0.324 BiArcFit2)
            // for non-unit tangents at |v| in {0.01, 1, 100} and near-threshold moderate-scale decisions.

            // 1. Non-unit arch: p1=(0,0), t1=(0,1.5), p2=(L,0), t2=(0,-0.5)
            var arch001 = new BiArcFit2(Vector2d.Zero, new Vector2d(0, 1.5), new Vector2d(0.01, 0), new Vector2d(0, -0.5));
            Assert.False(arch001.Arc1IsSegment);
            Assert.False(arch001.Arc2IsSegment);
            Assert.Equal(0.005345224838248488, arch001.FitD1);
            Assert.Equal(0.005345224838248488, arch001.FitD2);
            AssertArcMatches(arch001.Arc1, new Vector2d(0.005357142857142857, 0), 0.0035714285714285718, true, 93.82255372927435, 180.0, exactEnd: true);
            AssertArcMatches(arch001.Arc2, new Vector2d(0.004642857142857143, 0), 0.010714285714285714, true, 0.0, 86.17744627072565, exactStart: true);

            var arch1 = new BiArcFit2(Vector2d.Zero, new Vector2d(0, 1.5), new Vector2d(1.0, 0), new Vector2d(0, -0.5));
            Assert.False(arch1.Arc1IsSegment);
            Assert.False(arch1.Arc2IsSegment);
            Assert.Equal(0.5345224838248488, arch1.FitD1);
            Assert.Equal(0.5345224838248488, arch1.FitD2);
            AssertArcMatches(arch1.Arc1, new Vector2d(0.5357142857142858, 0), 0.3571428571428572, true, 93.82255372927436, 180.0, exactEnd: true);
            AssertArcMatches(arch1.Arc2, new Vector2d(0.4642857142857142, 0), 1.0714285714285716, true, 0.0, 86.17744627072564, exactStart: true);

            var arch100 = new BiArcFit2(Vector2d.Zero, new Vector2d(0, 1.5), new Vector2d(100.0, 0), new Vector2d(0, -0.5));
            Assert.False(arch100.Arc1IsSegment);
            Assert.False(arch100.Arc2IsSegment);
            Assert.Equal(53.452248382484875, arch100.FitD1);
            Assert.Equal(53.452248382484875, arch100.FitD2);
            AssertArcMatches(arch100.Arc1, new Vector2d(53.57142857142857, 0), 35.714285714285715, true, 93.82255372927435, 180.0, exactEnd: true);
            AssertArcMatches(arch100.Arc2, new Vector2d(46.42857142857143, 0), 107.14285714285714, true, 0.0, 86.17744627072565, exactStart: true);

            // 2. Non-unit asymmetric: p1=(0,0), t1=(0.3,1.5), p2=(L,0), t2=(1.2,-0.4)
            var asym001 = new BiArcFit2(Vector2d.Zero, new Vector2d(0.3, 1.5), new Vector2d(0.01, 0), new Vector2d(1.2, -0.4));
            Assert.False(asym001.Arc1IsSegment);
            Assert.False(asym001.Arc2IsSegment);
            Assert.Equal(0.002721194826988526, asym001.FitD1);
            Assert.Equal(0.002721194826988526, asym001.FitD2);
            AssertArcMatches(asym001.Arc1, new Vector2d(0.0032127443394575584, -0.0006425488678915116), 0.002141829559638372, true, 80.11038866942975, 168.6900675259798);
            AssertArcMatches(asym001.Arc2, new Vector2d(0.024837270412811255, 0.044511811238433764), 0.037093176032028136, true, -116.67260301708575, -108.43494882292202);

            var asym1 = new BiArcFit2(Vector2d.Zero, new Vector2d(0.3, 1.5), new Vector2d(1.0, 0), new Vector2d(1.2, -0.4));
            Assert.False(asym1.Arc1IsSegment);
            Assert.False(asym1.Arc2IsSegment);
            Assert.Equal(0.2721194826988526, asym1.FitD1);
            Assert.Equal(0.2721194826988526, asym1.FitD2);
            AssertArcMatches(asym1.Arc1, new Vector2d(0.32127443394575583, -0.06425488678915116), 0.2141829559638372, true, 80.11038866942975, 168.6900675259798);
            AssertArcMatches(asym1.Arc2, new Vector2d(2.483727041281125, 4.451181123843375), 3.709317603202812, true, -116.67260301708575, -108.43494882292202);

            var asym100 = new BiArcFit2(Vector2d.Zero, new Vector2d(0.3, 1.5), new Vector2d(100.0, 0), new Vector2d(1.2, -0.4));
            Assert.False(asym100.Arc1IsSegment);
            Assert.False(asym100.Arc2IsSegment);
            Assert.Equal(27.211948269885255, asym100.FitD1);
            Assert.Equal(27.211948269885255, asym100.FitD2);
            AssertArcMatches(asym100.Arc1, new Vector2d(32.12744339457558, -6.425488678915115), 21.418295596383718, true, 80.11038866942974, 168.6900675259798);
            AssertArcMatches(asym100.Arc2, new Vector2d(248.37270412811276, 445.1181123843382), 370.93176032028185, true, -116.67260301708575, -108.43494882292202);

            // 3. Non-unit explicit d1: p1=(0,0), t1=(1.2,0.4), p2=(L,0.5*L), t2=(0.3,1.4), d1=0.4*L
            var d1001 = new BiArcFit2(Vector2d.Zero, new Vector2d(1.2, 0.4), new Vector2d(0.01, 0.005), new Vector2d(0.3, 1.4), 0.004);
            Assert.False(d1001.Arc1IsSegment);
            Assert.False(d1001.Arc2IsSegment);
            Assert.Equal(0.004, d1001.FitD1);
            Assert.Equal(0.0006298449612403103, d1001.FitD2);
            AssertArcMatches(d1001.Arc1, new Vector2d(-0.02220640236002314, 0.06661920708006941), 0.05551600590005785, true, -71.56505117707799, -63.49773814715656);
            AssertArcMatches(d1001.Arc2, new Vector2d(0.008144724823706099, 0.005397558966348693), 0.0013251965544956446, true, -58.73935347592282, -12.094757077012098);

            var d11 = new BiArcFit2(Vector2d.Zero, new Vector2d(1.2, 0.4), new Vector2d(1.0, 0.5), new Vector2d(0.3, 1.4), 0.4);
            Assert.False(d11.Arc1IsSegment);
            Assert.False(d11.Arc2IsSegment);
            Assert.Equal(0.4, d11.FitD1);
            Assert.Equal(0.06298449612403106, d11.FitD2);
            AssertArcMatches(d11.Arc1, new Vector2d(-2.220640236002315, 6.661920708006944), 5.551600590005787, true, -71.56505117707799, -63.49773814715656);
            AssertArcMatches(d11.Arc2, new Vector2d(0.8144724823706097, 0.5397558966348693), 0.13251965544956457, true, -58.739353475922755, -12.094757077012094);

            var d1100 = new BiArcFit2(Vector2d.Zero, new Vector2d(1.2, 0.4), new Vector2d(100.0, 50.0), new Vector2d(0.3, 1.4), 40.0);
            Assert.False(d1100.Arc1IsSegment);
            Assert.False(d1100.Arc2IsSegment);
            Assert.Equal(40.0, d1100.FitD1);
            Assert.Equal(6.2984496124031, d1100.FitD2);
            AssertArcMatches(d1100.Arc1, new Vector2d(-222.06402360023114, 666.1920708006934), 555.1600590005778, true, -71.56505117707799, -63.49773814715656);
            AssertArcMatches(d1100.Arc2, new Vector2d(81.44724823706099, 53.975589663486936), 13.251965544956443, true, -58.73935347592284, -12.094757077012117);

            // 4. Moderate-scale threshold boundaries matching origin/master (kills dropping moderate-scale guards
            //    in Fit() perpTol, SetArcFromEdge chordTol, and Fit(d1) denomTol):
            var nearPerp001 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, new Vector2d(0.01, 5e-9), Vector2d.AxisY);
            Assert.True(double.IsPositiveInfinity(nearPerp001.FitD1));
            AssertArcMatches(nearPerp001.Arc1, new Vector2d(0.0025, 1.25e-9), 0.0025000000000003127, true, 2.8647889756538777e-5, 180.00002864788976);

            var nearPerp100 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, new Vector2d(100.0, 5e-8), Vector2d.AxisY);
            Assert.Equal(50000000000.0, nearPerp100.FitD1);
            AssertArcMatches(nearPerp100.Arc1, new Vector2d(25.0, 0.0), 25.0, true, 5.729577951308232e-8, 180.0, exactEnd: true);
            AssertArcMatches(nearPerp100.Arc2, new Vector2d(75.0, 5e-8), 25.0, false, -179.99999994270422, 0.0, exactEnd: true);

            var nearChord001 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, new Vector2d(0.01, 5e-9), Vector2d.AxisX);
            Assert.True(nearChord001.Arc1IsSegment);
            Assert.True(nearChord001.Arc2IsSegment);
            Assert.Equal(0.002500000000000625, nearChord001.FitD1);

            var nearChord100 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, new Vector2d(100.0, 5e-8), Vector2d.AxisX);
            Assert.False(nearChord100.Arc1IsSegment);
            Assert.False(nearChord100.Arc2IsSegment);
            Assert.Equal(25.0, nearChord100.FitD1);
            AssertArcMatches(nearChord100.Arc1, new Vector2d(0.0, 50000000000.0), 50000000000.0, false, -90.0, -89.99999994270422, exactStart: true);
            AssertArcMatches(nearChord100.Arc2, new Vector2d(100.0, -50000000000.0), 50000000000.0, true, 90.0, 90.00000005729578, exactStart: true);

            var nearDenom001 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, new Vector2d(0.01, -0.004 + 5e-7), Vector2d.AxisY, 0.004);
            Assert.Equal(0.004, nearDenom001.FitD1);
            Assert.True(double.IsPositiveInfinity(nearDenom001.FitD2));
            AssertArcMatches(nearDenom001.Arc1, new Vector2d(0.0, -0.004000000031253907), 0.004000000031253907, true, 0.007162420081056189, 90.0, exactEnd: true);
            AssertArcMatches(nearDenom001.Arc2, new Vector2d(0.007, -0.0039995000000000005), 0.003, false, 180.0, 360.0, exactStart: true, exactEnd: true);

            var nearDenom100 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisX, new Vector2d(100.0, -40.0 + 5e-6), Vector2d.AxisY, 40.0);
            Assert.Equal(40.0, nearDenom100.FitD1);
            Assert.Equal(359999959.88573354, nearDenom100.FitD2);
            AssertArcMatches(nearDenom100.Arc1, new Vector2d(0.0, -40.000006666667225), 40.000006666667225, true, 9.549296588120765e-6, 90.0, exactEnd: true);
            AssertArcMatches(nearDenom100.Arc2, new Vector2d(70.00000333333313, -39.999995), 29.999996666666874, false, -179.99999045070342, 0.0, exactEnd: true);
        }

        [Fact]
        public void Fit_LargeScale_FixesFalseReversalAndRotatedThresholds()
        {
            // Large-scale defects on origin/master:
            // 1. get_arc absolute DistanceSquared > ZeroTolerance falsely reverses a valid non-reversed arc
            //    at 2^42 because floating-point endpoint rounding (~1e-3) has squared error ~1e-6 > 1e-8.
            double sLarge = Math.Pow(2, 42);
            Vector2d t1Rot = new Vector2d(1.0, 0.5).Normalized;
            Vector2d t2Rot = new Vector2d(0.4, 1.0).Normalized;
            Vector2d p2Large = new Vector2d(1.5 * sLarge, 0.7 * sLarge);
            var fitLarge = new BiArcFit2(Vector2d.Zero, t1Rot, p2Large, t2Rot);
            Assert.False(fitLarge.Arc1IsSegment);
            Assert.False(fitLarge.Arc2IsSegment);
            Assert.True(fitLarge.Curve1.SampleT(0.0).Distance(Vector2d.Zero) <= 1e-10 * sLarge);
            Assert.True(fitLarge.Curve2.SampleT(1.0).Distance(p2Large) <= 1e-10 * sLarge);
            Assert.True(fitLarge.Curve1.SampleT(1.0).Distance(fitLarge.Curve2.SampleT(0.0)) <= 1e-10 * sLarge);

            // 2. perpT1 absolute Epsilon fails on rotated two-semicircles at 2^30 (v.Dot(t1) rounding > 1e-8).
            double sSemi = Math.Pow(2, 30);
            double theta = 0.5;
            Vector2d u = new Vector2d(Math.Cos(theta), Math.Sin(theta));
            Vector2d n = new Vector2d(-Math.Sin(theta), Math.Cos(theta));
            Vector2d p2Semi = sSemi * u;
            var fitSemi = new BiArcFit2(Vector2d.Zero, n, p2Semi, n);
            Assert.True(double.IsPositiveInfinity(fitSemi.FitD1));
            Assert.False(fitSemi.Arc1IsSegment);
            Assert.False(fitSemi.Arc2IsSegment);
            Assert.True(fitSemi.Curve1.SampleT(0.0).Distance(Vector2d.Zero) <= 1e-10 * sSemi);
            Assert.True(fitSemi.Curve2.SampleT(1.0).Distance(p2Semi) <= 1e-10 * sSemi);

            // 3. SetArcFromEdge absolute Epsilon fails on rotated collinear tangents at 2^30 (chord.Dot(n1) rounding > 1e-8).
            var fitCol = new BiArcFit2(Vector2d.Zero, u, p2Semi, u);
            Assert.True(fitCol.Arc1IsSegment);
            Assert.True(fitCol.Arc2IsSegment);
            Assert.False(double.IsPositiveInfinity(fitCol.FitD1));
        }

        [Fact]
        public void CoincidentPointsAndZeroD1_StayFiniteAndValid()
        {
            Vector2d p = new Vector2d(1.5, -0.5);
            var fitSame = new BiArcFit2(p, Vector2d.AxisX, p, Vector2d.AxisX);
            Assert.True(fitSame.Curve1.SampleT(0).IsFinite);
            Assert.True(fitSame.Curve2.SampleT(1).IsFinite);

            var fitZeroD1 = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, Vector2d.AxisX, -Vector2d.AxisY, 0.0);
            Assert.True(fitZeroD1.Curve1.SampleT(0).IsFinite);
            Assert.True(fitZeroD1.Curve2.SampleT(1).IsFinite);
        }

        [Fact]
        public void Fit_BandBoundarySliver_PinsIntendedParityVsScaleBehaviour()
        {
            // Pins the documented sliver where the relative tolerance straddles Epsilon across the [1e-3, 1e3] band edge:
            // p1=(0,0), p2=(0.5,0), t1=t2=normalize(1.5e-8, 1).
            // At scale 1 (|v|=0.5, inside [1e-3, 1e3]), v·t1 ≈ 7.5e-9 < Epsilon (1e-8) -> semicircle (FitD1 = +Inf),
            // matching upstream 1.0.324 bit-for-bit.
            // At scale 2^-9 (|v|=2^-10 < 1e-3, outside the band), relative perpTol = Epsilon * |v| < v·t1 -> finite FitD1.
            Vector2d t = new Vector2d(1.5e-8, 1.0).Normalized;
            var atOne = new BiArcFit2(Vector2d.Zero, t, new Vector2d(0.5, 0.0), t);
            Assert.True(double.IsPositiveInfinity(atOne.FitD1));
            Assert.True(double.IsPositiveInfinity(atOne.FitD2));

            double s = Math.Pow(2, -9);
            var atSmall = new BiArcFit2(Vector2d.Zero, t, new Vector2d(0.5 * s, 0.0), t);
            Assert.False(double.IsPositiveInfinity(atSmall.FitD1));
            Assert.True(MathUtil.IsFinite(atSmall.FitD1));
            Assert.True(atSmall.Curve1.SampleT(0.0).Distance(Vector2d.Zero) <= 1e-12 * s);
            Assert.True(atSmall.Curve2.SampleT(1.0).Distance(new Vector2d(0.5 * s, 0.0)) <= 1e-12 * s);
        }
    }
}
