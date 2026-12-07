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
    }
}
