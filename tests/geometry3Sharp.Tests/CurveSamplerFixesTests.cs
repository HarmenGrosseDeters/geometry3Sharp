using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> CurveSampler2, SampledArcLengthParam(2d) and the constrained smoothing and filter of CurveUtils2 (#3930, wave R10). </summary>
    public class CurveSamplerFixesTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);
        static Vector3d V(double x, double y, double z) => new Vector3d(x, y, z);
        static List<Vector2d> Points(VectorArray2d v) => v.AsVector2d().ToList();

        // ---- CurveSampler2 -------------------------------------------------------------------------------------------------

        static NURBSCurve2 Nurbs(Similarity s, int degree = 2)
        {
            Vector2d[] ctrl = new[] { V(0, 0), V(1, 3), V(4, 2), V(5, -1), V(8, 0), V(9, 2) }.Select(s.Apply2d).ToArray();
            return new NURBSCurve2(ctrl.Length, ctrl, new double[] { 1, 2, 1, 1, 0.5, 1 }, degree, false, true);
        }

        /// <summary> "you may set that subinterval with SetTimeInterval": the samples start and end there and hold the knots in between. </summary>
        [Theory]
        [InlineData(0, 0.6)]        // inner knots at 0.25, 0.5, 0.75
        [InlineData(0.3, 1)]
        [InlineData(0.25, 0.75)]
        [InlineData(0.3, 0.4)]
        [InlineData(0, 1)]
        public void Nurbs_OnASubinterval_IsSampledThere(double t0, double t1)
        {
            NURBSCurve2 whole = Nurbs(Similarity.Identity), part = Nurbs(Similarity.Identity);
            part.SetTimeInterval(t0, t1);
            foreach (double spacing in new[] { 0.05, 100 }) {
                List<Vector2d> v = Points(CurveSampler2.AutoSample(part, spacing, 0.1));
                Assert.Equal(whole.GetPosition(t0), v[0]);
                Assert.Equal(whole.GetPosition(t1), v[v.Count - 1]);
                Assert.All(new[] { 0.25, 0.5, 0.75 }.Where(k => k > t0 && k < t1), k => Assert.Contains(whole.GetPosition(k), v));
                Assert.Equal(v.Count, v.Distinct().Count());
                if (spacing < 1) {
                    double length = whole.GetLength(t0, t1);
                    Assert.InRange(new PolyLine2d(v).ArcLength, 0.999 * length, length * (1 + 1e-9));
                    Assert.InRange(v.Count, length / spacing, length / spacing + 6);
                }
            }
        }

        /// <summary> "can call SampleT in range [0,ParamLength]": on a part of the curve this is the part, for a copy of it too. </summary>
        [Fact]
        public void SampleT_OnASubinterval_IsThePart()
        {
            var nurbs = new NURBSCurve2(3, new[] { V(0, 0), V(2, 4), V(4, 0) }, new double[] { 1, 1, 1 }, 2, false, true);
            var bezier = new BezierCurve2(3, new[] { V(0, 0), V(1, 2), V(3, 2), V(4, 0) });
            foreach (BaseCurve2 c in new BaseCurve2[] { nurbs, bezier }) {
                c.SetTimeInterval(0.5, 1);
                var part = (IParametricCurve2d)c;
                foreach (IParametricCurve2d p in new[] { part, part.Clone() }) {
                    Assert.Equal(0.5, p.ParamLength);
                    Assert.Equal(new[] { c.GetPosition(0.5), c.GetPosition(0.75), c.GetPosition(1) }, Points(CurveSampler2.SampleT(p, 3)));
                    Assert.Equal(c.GetFirstDerivative(0.75).Normalized, p.TangentT(0.25));
                    Assert.Equal(Points(CurveSampler2.AutoSample(part, 0.1, 0.1)), Points(CurveSampler2.AutoSample(p, 0.1, 0.1)));
                }
            }
        }

        /// <summary> A periodic curve repeats: a part across or behind the seam has the corners there. </summary>
        [Theory]
        [InlineData(1.1, 1.9, 3)]
        [InlineData(0.9, 1.1, 1)]
        [InlineData(-0.1, 1.1, 5)]
        [InlineData(-0.9, -0.1, 3)]
        [InlineData(1, 2, 3)]
        public void Nurbs_PeriodicPart_HasTheCornersInside(double t0, double t1, int inside)
        {
            Vector2d[] square = { V(0, 0), V(1, 0), V(1, 1), V(0, 1) };
            var c = new NURBSCurve2(4, square, new double[] { 1, 1, 1, 1 }, 1, true, false);
            c.SetTimeInterval(t0, t1);
            List<Vector2d> v = Points(CurveSampler2.AutoSample(c, 100, 0.1));
            Assert.Equal(inside, v.Skip(1).Take(v.Count - 2).Count(p => square.Any(q => q.Distance(p) < 1e-12)));
            Assert.Equal(4 * (t1 - t0), new PolyLine2d(v).ArcLength, 12);
        }

        /// <summary> An open curve has nothing behind its ends: an interval beyond them gives the samples of the curve. </summary>
        [Fact]
        public void Nurbs_OpenBehindItsEnds_IsTheCurve()
        {
            NURBSCurve2 whole = Nurbs(Similarity.Identity), c = Nurbs(Similarity.Identity);
            c.SetTimeInterval(-1, 2);
            Assert.Equal(Points(CurveSampler2.AutoSample(whole, 0.3, 0.1)), Points(CurveSampler2.AutoSample(c, 0.3, 0.1)));
            c.SetTimeInterval(0.25, 2);
            whole.SetTimeInterval(0.25, 1);
            Assert.Equal(Points(CurveSampler2.AutoSample(whole, 0.3, 0.1)), Points(CurveSampler2.AutoSample(c, 0.3, 0.1)));
        }

        /// <summary> An end of the interval that is a knot up to rounding, eg 0.6 and 3 * 0.2, gives no repeated point. </summary>
        [Fact]
        public void Nurbs_BetweenTwoKnots_HasNoRepeatedPoint()
        {
            var rnd = new Random(8);
            for (int n = 4; n < 13; ++n) {
                for (int degree = 1; degree < 4; ++degree) {
                    foreach (bool periodic in new[] { false, true }) {
                        Vector2d[] ctrl = Enumerable.Range(0, n).Select(i => V(9 * rnd.NextDouble(), 9 * rnd.NextDouble())).ToArray();
                        var c = new NURBSCurve2(n, ctrl, ctrl.Select(p => 1.0).ToArray(), degree, periodic, periodic == false);
                        int spans = periodic ? n : n - degree;
                        for (int a = periodic ? -spans : 0; a < spans; ++a) {
                            for (int b = a + 1; b <= (periodic ? 2 * spans : spans); b += 1 + rnd.Next(3)) {
                                c.SetTimeInterval((double)a / spans, (double)b / spans);
                                List<Vector2d> v = Points(CurveSampler2.AutoSample(c, 100, 0.1));
                                Assert.True(v.Count == 2 * (b - a) + 1, $"{n} {degree} {periodic} {a} {b}: {v.Count} points");
                                Assert.All(Enumerable.Range(1, v.Count - 1), i => Assert.True(v[i].Distance(v[i - 1]) > 1e-9));
                            }
                        }
                    }
                }
            }
        }

        /// <summary> So far from 0 that a turn is not to be told from the next one: refused, not endless. </summary>
        [Theory]
        [InlineData(9.1e15, 9.2e15)]
        [InlineData(-1e300, 0)]
        [InlineData(0, double.PositiveInfinity)]
        public void Nurbs_PeriodicFarAway_IsRefused(double t0, double t1)
        {
            var c = new NURBSCurve2(4, new[] { V(0, 0), V(1, 0), V(1, 1), V(0, 1) }, new double[] { 1, 1, 1, 1 }, 1, true, false);
            c.SetTimeInterval(t0, t1);
            Assert.Throws<ArgumentException>(() => CurveSampler2.AutoSample(c, 100, 0.1));
        }

        [Fact]
        public void OneSample_IsTheStart()
        {
            var seg = new Segment2d(V(1, 2), V(5, 2));
            Assert.Equal(new[] { V(1, 2) }, Points(CurveSampler2.SampleT(seg, 1)));
            Assert.Equal(new[] { V(2, 2) }, Points(CurveSampler2.SampleTRange(seg, 1, 0.25, 0.75)));
            Assert.Equal(new[] { new Circle2d(2).SampleT(0) }, Points(CurveSampler2.SampleT(new Circle2d(2), 1)));
            Assert.Equal(0, CurveSampler2.SampleT(seg, 0).Count);
            // more samples are as before
            Assert.Equal(new[] { V(1, 2), V(3, 2), V(5, 2) }, Points(CurveSampler2.SampleT(seg, 3)));
            Assert.Equal(new[] { V(2, 2), V(4, 2) }, Points(CurveSampler2.SampleTRange(seg, 2, 0.25, 0.75)));
        }

        /// <summary> "gets at least three points at any spacing", also if the curve is one point; an open one keeps its two ends. </summary>
        [Fact]
        public void CurveWithoutLength_HasThePointsOfItsKind()
        {
            var circle = new Circle2d(V(3, 4), 0);
            Assert.Equal(new[] { V(3, 4), V(3, 4), V(3, 4) }, Points(CurveSampler2.AutoSample(circle, 0.5, 0.5)));
            Assert.Equal(3, CurveSampler2.SampleArcLen(circle, 0.5).Count);
            Assert.Equal(new[] { V(3, 4), V(3, 4) }, Points(CurveSampler2.SampleArcLen(new Arc2d(V(3, 4), 0, 0, 90), 0.5)));
            // the half circle and the diameter get a sample between their ends, or the polygon would be flat; the arc without length gets none
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] { new Arc2d(Vector2d.Zero, 1, 0, 180), new Segment2d(V(-1, 0), V(1, 0)), new Arc2d(V(1, 0), 0, 0, 90) }) { IsClosed = true };
            Assert.Equal(5, CurveSampler2.AutoSample((IParametricCurve2d)seq, 100, 1).Count);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Sampler_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            NURBSCurve2 a = Nurbs(Similarity.Identity), b = Nurbs(s);
            a.SetTimeInterval(0.1, 0.8); b.SetTimeInterval(0.1, 0.8);
            Near(s, Points(CurveSampler2.AutoSample(a, 0.31, 1)), Points(CurveSampler2.AutoSample(b, 0.31 * s.Scale, 1)));
        }

        static void Near(Similarity s, IList<Vector2d> expected, IList<Vector2d> moved)
        {
            Assert.Equal(expected.Count, moved.Count);
            for (int i = 0; i < expected.Count; ++i) {
                if (s.IsExact) Assert.Equal(s.Apply2d(expected[i]), moved[i]);
                else Assert.True(s.Apply2d(expected[i]).Distance(moved[i]) < 100 * s.Scale * s.Resolution(10), i + ": " + moved[i]);
            }
        }

        // ---- SampledArcLengthParam -----------------------------------------------------------------------------------------

        static Vector3d To3(Vector2d v) => new Vector3d(v.x, v.y, 0);

        // the 2D class and the 3D class on the same points: they have to agree
        static CurveSample2d Sample(double f, params Vector2d[] pts)
        {
            CurveSample2d s = new SampledArcLengthParam2d(pts).Sample(f);
            CurveSample s3 = new SampledArcLengthParam(pts.Select(To3)).Sample(f);
            Assert.True(s3.position.Distance(To3(s.position)) < 1e-14 && s3.tangent.Distance(To3(s.tangent)) < 1e-14, s3.tangent + " " + s.tangent);
            return s;
        }

        static void Near(Vector2d expected, Vector2d v, double tol = 1e-12) => Assert.True(expected.Distance(v) < tol, expected + " " + v);

        /// <summary> Zigzag: the tangents at the two ends of the middle segment are (0,1) and (0,-1), so in its middle they cancel. </summary>
        [Fact]
        public void Tangent_OppositeAtBothEnds_IsThatOfTheSegment()
        {
            Vector2d[] zigzag = { V(0, 0), V(1, 0), V(0, 1), V(1, -1) };
            double r = Math.Sqrt(0.5);
            Near(V(-r, r), Sample(1 + r, zigzag).tangent);
            Near(V(0, 1), Sample(1 + 0.9 * r, zigzag).tangent);
            Near(V(0, -1), Sample(1 + 1.1 * r, zigzag).tangent);
        }

        /// <summary> At the tip of a spike the neighbours are the same point. </summary>
        [Fact]
        public void Tangent_AtTheTipOfASpike_IsThatOfTheSegment()
        {
            Vector2d[] spike = { V(0, 0), V(2, 0), V(0, 0), V(0, 3) };
            Near(V(1, 0), Sample(1, spike).tangent);
            Near(V(1, 0), Sample(1.999, spike).tangent);
            Near(V(-1, 0), Sample(2, spike).tangent);
            Near(V(2, 0), Sample(2, spike).position);
        }

        /// <summary> Right angle: a quarter of the way on, the direction is between (1,1)/sqrt(2) and (0,1), with the length 1. </summary>
        [Fact]
        public void Tangent_IsAUnitVector()
        {
            Vector2d[] corner = { V(0, 0), V(1, 0), V(1, 1) };
            double r = Math.Sqrt(0.5);
            Near(V(0.75 * r, 0.75 * r + 0.25).Normalized, Sample(1.25, corner).tangent);
            Near(V(r, r), Sample(1, corner).tangent);
            Near(V(1, 0), Sample(0, corner).tangent);
            Near(V(0, 1), Sample(2, corner).tangent);

            var rnd = new Random(3);
            for (int k = 0; k < 2000; ++k) {
                // small integers: repeated points, spikes and opposite tangents are common
                Vector2d[] p = Enumerable.Range(0, 2 + rnd.Next(8)).Select(i => V(rnd.Next(3), rnd.Next(3))).ToArray();
                double length = new SampledArcLengthParam2d(p).ArcLength;
                Assert.Equal(new PolyLine2d(p).ArcLength, length, 12);
                foreach (double f in new[] { -1, 0, 0.5 * length, length * rnd.NextDouble(), length, length + 1 }) {
                    CurveSample2d s = Sample(f, p);
                    Assert.Equal(length > 0 ? 1.0 : 0.0, s.tangent.Length, 12);
                    Assert.True(new PolyLine2d(p).DistanceSquared(s.position) < 1e-24 || length == 0);
                }
            }
        }

        [Fact]
        public void RepeatedEnds_HaveATangent()
        {
            Vector2d[] p = { V(1, 1), V(1, 1), V(1, 1), V(4, 1), V(4, 5), V(4, 5) };
            Near(V(1, 0), Sample(0, p).tangent);
            Near(V(0, 1), Sample(7, p).tangent);
        }

        /// <summary> Samples that are almost one point have a direction too. </summary>
        [Theory]
        [InlineData(1e-17)]
        [InlineData(1e-200)]
        [InlineData(double.Epsilon)]
        public void TinySegments_HaveATangent(double tiny)
        {
            foreach (Vector2d[] v in new[] { new[] { V(0, 0), V(tiny, 0), V(1, 0) }, new[] { V(-1, 0), V(-tiny, 0), V(0, 0) }, new[] { V(0, 0), V(tiny, 0) } }) {
                var p = new SampledArcLengthParam2d(v);
                var q = new SampledArcLengthParam(v.Select(To3));
                foreach (double f in new[] { 0, 0.3, 1 }) {
                    Assert.Equal(V(1, 0), p.Sample(f * p.ArcLength).tangent);
                    Assert.Equal(V(1, 0, 0), q.Sample(f * q.ArcLength).tangent);
                }
            }
        }

        [Fact]
        public void OnePoint_IsAllThereIs()
        {
            foreach (double f in new double[] { -1, 0, 1 }) {
                CurveSample2d s = Sample(f, V(3, 4));
                Assert.Equal(V(3, 4), s.position);
                Assert.Equal(Vector2d.Zero, s.tangent);
            }
            Assert.Equal(0.0, new SampledArcLengthParam(new[] { V(1, 2, 3) }).ArcLength);
            Assert.Throws<ArgumentException>(() => new SampledArcLengthParam(new Vector3d[0]));
            Assert.Throws<ArgumentException>(() => new SampledArcLengthParam2d(new Vector2d[0]));
            // an axis of one point has no direction
            var g = new Curve3Curve3RevolveGenerator() { Curve = new[] { V(1, 0, 0), V(1, 1, 0) }, Axis = new[] { V(0, 0, 0) } };
            Assert.Throws<ArgumentException>(() => g.Generate());
        }

        /// <summary> The hint is only a hint: too small, too large, absurd or right, the curve is the same. </summary>
        [Theory]
        [InlineData(-5)]
        [InlineData(-1)]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(int.MaxValue)]
        public void CountHint_ChangesNothing(int hint)
        {
            IEnumerable<Vector3d> points() { yield return V(0, 0, 0); yield return V(3, 4, 0); yield return V(3, 4, 12); }
            var p = new SampledArcLengthParam(points(), hint);
            Assert.Equal(17.0, p.ArcLength);
            Assert.Equal(V(3, 4, 6), p.Sample(11).position);
            var q = new SampledArcLengthParam2d(points().Select(v => v.yz), hint);
            Assert.Equal(16.0, q.ArcLength);
            Assert.Equal(V(4, 6), q.Sample(10).position);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void ArcLengthParam_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d[] pts = { V(0, 0), V(1, 0), V(0, 1), V(1, -1), V(3, 2), V(3, 2), V(2, 7), V(3, 2) }, moved = pts.Select(s.Apply2d).ToArray();
            var a = new SampledArcLengthParam2d(pts);
            var b = new SampledArcLengthParam2d(moved);
            Vector2d origin = s.Apply2d(Vector2d.Zero);
            for (int k = 0; k <= 20; ++k) {
                double f = 0.05 * k * a.ArcLength;
                CurveSample2d x = a.Sample(f), y = b.Sample(f * s.Scale);
                Near(s, new[] { x.position }, new[] { y.position });
                Vector2d turned = (s.Apply2d(x.tangent) - origin) / s.Scale;
                if (s.IsExact) Assert.Equal(x.tangent, y.tangent);
                else Assert.True(turned.Distance(y.tangent) < 1000 * s.Resolution(10), k + ": " + turned + " " + y.tangent);
            }
        }

        // ---- CurveUtils2 ---------------------------------------------------------------------------------------------------

        // the tip (0,4) goes down to (0,2), between the notch (0,1) and the old tip
        static readonly Vector2d[] Chevron = { V(0, 4), V(-4, 0), V(0, 1), V(4, 0) };
        // vertex 0 lies under an arm: on x = 0 the gap 0 < y < 10/3 is outside, and the arm above it is inside
        static readonly Vector2d[] UnderAnArm = { V(0, 0), V(-4, 4), V(2, 3), V(2, 6), V(-8, 6), V(-8, -2), V(8, -2), V(4, 4) };

        [Fact]
        public void Smoothing_WithoutShrinkOrGrow_KeepsTheTip()
        {
            var p = new Polygon2d(Chevron);
            CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 100, false, true);
            Assert.Equal(V(0, 4), p[0]);
            Assert.Equal(V(0, 0.5), p[2]);          // the notch goes out
            p = new Polygon2d(UnderAnArm);
            CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 100, true, false);
            Assert.Equal(V(0, 0), p[0]);
        }

        /// <summary> A vertex in the middle of an edge slides along it: rounding does not decide whether it may. </summary>
        [Fact]
        public void Smoothing_AlongAnEdge_IsAllowed()
        {
            var rnd = new Random(3);
            int moved = 0, all = 0;
            for (int k = 0; k < 300; ++k) {
                double a = 7 * rnd.NextDouble();
                Vector2d x = V(Math.Cos(a), Math.Sin(a)), y = x.Perp;
                // (also far from the origin on each side)
                Vector2d far = (k % 5) switch { 0 => V(0, 0), 1 => V(-5e6, 0), 2 => V(5e6, 0), 3 => V(0, -5e6), _ => V(0, 5e6) };
                Vector2d[] corners = { far, far + 10 * x, far + 10 * x + 5 * y, far + 5 * y };
                var pts = new List<Vector2d>();
                for (int e = 0; e < 4; ++e) {
                    pts.Add(corners[e]);
                    foreach (double t in new[] { 0.1 + 0.2 * rnd.NextDouble(), 0.4 + 0.2 * rnd.NextDouble(), 0.7 + 0.2 * rnd.NextDouble() })
                        pts.Add(Vector2d.Lerp(corners[e], corners[(e + 1) % 4], t));
                }
                var input = new Polygon2d(pts);
                var p = new Polygon2d(pts);
                CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 100, false, true);
                for (int i = 0; i < 16; ++i) {
                    if (i % 4 == 0) continue;
                    // (the middle of the neighbours counts as before)
                    bool may = input.Contains(0.5 * (input[i - 1] + input[(i + 1) % 16])) == false;
                    all += may ? 1 : 0;
                    moved += (p[i] != input[i]) ? 1 : 0;
                    Assert.Equal(may, p[i] != input[i]);
                    Assert.True(Math.Sqrt(input.DistanceSquared(p[i])) < (k % 5 == 0 ? 1e-14 : 1e-8));
                }
            }
            Assert.True(moved > 1000 && moved == all, moved + " " + all);
        }

        /// <summary> As before, a vertex stays if the middle of its neighbours is on the wrong side, also where a short step would be allowed. </summary>
        [Fact]
        public void Smoothing_TowardsTheWrongSide_IsNotStarted()
        {
            // the middle (0,4) of the neighbours is in the arm, half the way to it (0,2) in the gap below
            var p = new Polygon2d(UnderAnArm);
            CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 0.5, false, true);
            Assert.Equal(V(0, 0), p[0]);
        }

        /// <summary> Random stars and zigzags: every vertex is where it was, or on the allowed side and within max_dist. </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Smoothing_RandomPolygons_StayOnTheAllowedSide(bool perVertex)
        {
            var rnd = new Random(7);
            int moved = 0;
            for (int k = 0; k < 600; ++k) {
                int n = 4 + rnd.Next(12);
                bool star = (k / 6) % 2 == 0;       // or a strip with a zigzag
                var input = new Polygon2d(Enumerable.Range(0, n).Select(i => star ? (1 + 9 * rnd.NextDouble()) * V(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n))
                    : V(i + rnd.NextDouble(), (i % 2) * 5 * rnd.NextDouble())));
                bool shrink = k % 3 == 0, grow = k % 3 == 1;
                double max = (k % 2 == 0) ? 100 : 0.5;
                var p = new Polygon2d(input);
                CurveUtils2.LaplacianSmoothConstrained(p, 0.1 + 0.9 * rnd.NextDouble(), 1 + rnd.Next(5), max, shrink, grow, perVertex);
                for (int i = 0; i < n; ++i) {
                    if (p[i] == input[i]) continue;
                    moved++;
                    Assert.True(input.Contains(p[i]) ? shrink : grow, $"case {k}: {input[i]} went to {p[i]}");
                    Assert.True((perVertex ? input[i].Distance(p[i]) : Math.Sqrt(input.DistanceSquared(p[i]))) <= max);
                }
            }
            Assert.True(moved > 800, moved.ToString());
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Smoothing_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            // (not the round numbers themselves: there a middle can lie exactly on an edge, and rounding decides its side)
            var rnd = new Random(1);
            foreach (Vector2d[] pts in new[] { Chevron, UnderAnArm }.Select(v => v.Select(x => x + 0.1 * V(rnd.NextDouble(), rnd.NextDouble())).ToArray())) {
                foreach (bool shrink in new[] { true, false }) {
                    Polygon2d run(IEnumerable<Vector2d> v, double max) {
                        var p = new Polygon2d(v);
                        CurveUtils2.LaplacianSmoothConstrained(p, 0.4, 3, max, shrink, !shrink);
                        return p;
                    }
                    Near(s, run(pts, 100).Vertices, run(pts.Select(s.Apply2d), 100 * s.Scale).Vertices);
                }
            }
        }

        /// <summary> "Remove polygons and polygon-holes smaller than minArea": one of exactly minArea stays; one without area goes at any limit. </summary>
        [Fact]
        public void FilterDegenerate_ComparesHolesLikePolygons()
        {
            GeneralPolygon2d solid()
            {
                var g = new GeneralPolygon2d(new Polygon2d(new[] { V(0, 0), V(10, 0), V(10, 10), V(0, 10) }));
                g.AddHole(new Polygon2d(new[] { V(4, 4), V(4, 5), V(5, 5), V(5, 4) }));
                g.AddHole(new Polygon2d(new[] { V(1, 1), V(2, 2), V(3, 3) }), false, false);
                return g;
            }
            Assert.Equal(1.0, Assert.Single(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, 1.0)[0].Holes).Area);
            Assert.Equal(1.0, Assert.Single(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, 0)[0].Holes).Area);
            Assert.Empty(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, 1.0000001)[0].Holes);
            Assert.Equal(2, CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, -1)[0].Holes.Count);
            Assert.Single(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, 100));
            Assert.Empty(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid() }, 100.1));
        }
    }
}
