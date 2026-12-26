using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Wrong results found by probing curves and core math (antiparallel rotations, short curves). </summary>
    public class CurvesMathBugTests
    {
        // vectors that are opposite, or close to it, with different lengths (equal lengths normalize to exact negations)
        static (Vector3d, Vector3d)[] NearOpposite()
        {
            var r = new Random(11);
            double U() => 2 * r.NextDouble() - 1;
            var list = new System.Collections.Generic.List<(Vector3d, Vector3d)> {
                (new Vector3d(1, 1, 1), new Vector3d(-3, -3, -3)),
            };
            for (int i = 0; i < 2000; ++i) {
                var a = new Vector3d(U(), U(), U());
                var b = -a * (0.1 + 3 * r.NextDouble());
                if (i % 2 == 1)
                    b += new Vector3d(U(), U(), U()) * Math.Pow(10, -r.Next(1, 17));
                list.Add((a, b));
            }
            return list.ToArray();
        }

        [Fact]
        public void Quaterniond_FromTo_OppositeVectors_MapsFromOntoTo()
        {
            foreach (var (a, b) in NearOpposite()) {
                var q = Quaterniond.FromTo(a, b);
                Assert.True((q * a.Normalized - b.Normalized).Length < 1e-9, $"{a} -> {b}: {q * a.Normalized}");
                Assert.True(Math.Abs(q.Length - 1) < 1e-12);
            }
        }

        [Fact]
        public void Quaternionf_FromTo_OppositeVectors_MapsFromOntoTo()
        {
            foreach (var (ad, bd) in NearOpposite()) {
                Vector3f a = (Vector3f)ad, b = (Vector3f)bd;
                var q = Quaternionf.FromTo(a, b);
                Assert.True((q * a.Normalized - b.Normalized).Length < 1e-4f, $"{a} -> {b}: {q * a.Normalized}");
                Assert.True(Math.Abs(q.Length - 1) < 1e-5f);
            }
        }

        [Fact]
        public void Quaterniond_FromTo_PowerOfTwoScales_BitIdentical()
        {
            foreach (var (a, b) in NearOpposite().Take(200)) {
                var q = Quaterniond.FromTo(a, b);
                foreach (double s in new[] { 1.0 / 1024, 1024.0 }) {
                    var p = Quaterniond.FromTo(a * s, b * s);
                    Assert.True(p.x == q.x && p.y == q.y && p.z == q.z && p.w == q.w);
                }
            }
        }

        [Fact]
        public void Frame3f_AlignAxis_ToOppositeDirection_Aligns()
        {
            var r = new Random(5);
            for (int i = 0; i < 500; ++i) {
                var axis = new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized;
                var f = new Frame3f(Vector3f.Zero, (Quaternionf)new Quaterniond(axis, 360 * r.NextDouble()));
                Vector3f target = f.Z * -(float)(0.1 + 3 * r.NextDouble());
                f.AlignAxis(2, target);
                Assert.True((f.Z - target.Normalized).Length < 1e-4f);
            }
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(0.001)]
        [InlineData(1e-7)]
        public void VectorCot_ShortVectors_IsTheCotangent(double s)
        {
            Assert.Equal(1.0, MathUtil.VectorCot(new Vector3d(s, 0, 0), new Vector3d(s, s, 0)), 9);
            Assert.Equal(0.0, MathUtil.VectorCot(new Vector3d(s, 0, 0), new Vector3d(2 * s, 0, 0)));
            Assert.Equal(0.0, MathUtil.VectorCot(Vector3d.Zero, new Vector3d(s, 0, 0)));
        }

        static BezierCurve2 Bezier(double s)
        {
            return new BezierCurve2(3, new[] {
                new Vector2d(0, 0) * s, new Vector2d(3, 0.1) * s, new Vector2d(3.1, 0.2) * s, new Vector2d(3.2, 2) * s });
        }

        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-6)]
        [InlineData(1e-9)]
        public void BaseCurve2_SampleArcLength_ShortCurve_IsAtThatLength(double s)
        {
            var curve = Bezier(s);
            double total = curve.ArcLength;
            foreach (double f in new[] { 0.1, 0.37, 0.5, 0.9 }) {
                double t = curve.GetTime(f * total);
                Assert.True(Math.Abs(curve.GetLength(0, t) / total - f) < 2e-4, $"{f}: {curve.GetLength(0, t) / total}");
            }
        }

        [Fact]
        public void BaseCurve2_GetCurvature_ShortCurve_IsScaledCurvature()
        {
            double s = Math.Pow(2, -20);
            Assert.Equal(Bezier(1).GetCurvature(0.3) / s, Bezier(s).GetCurvature(0.3), 0);
            // a real cusp stays 0
            var cusp = new BezierCurve2(3, new[] { Vector2d.Zero, Vector2d.Zero, Vector2d.AxisX, Vector2d.One });
            Assert.Equal(0.0, cusp.GetCurvature(0));
            // and so does a speed that is nothing against the second derivative
            var nearCusp = new BezierCurve2(3, new[] { Vector2d.Zero, new Vector2d(1e-9, 0), Vector2d.One, Vector2d.AxisX });
            Assert.Equal(0.0, nearCusp.GetCurvature(0));
        }

        [Theory]
        // a fit whose second arc is shorter than the old absolute tolerance, so it was not turned around
        [InlineData(-0.0036795360379291396, 0.0024352307954967167, 0.11124236787136103, 0.9937933062716677,
            -0.004589858918725447, 0.008380560790365824, 0.4391576708469141, -0.898410006698675)]
        [InlineData(-0.000930235828706173, -0.0022611359284544063, -0.9736480313476211, -0.22805593842937338,
            -0.0008460902100643564, -0.008694627992200957, -0.9797907456740617, 0.2000252351366346)]
        [InlineData(-0.0007687790029536836, 0.0008246091901439285, -0.06859734521370835, 0.9976444277545138,
            -0.0007895964569363727, -0.0009958610711599985, -0.2913255228931947, -0.9566239803135852)]
        public void BiArcFit2_ShortArc_CurvesConnectTheEnds(double x1, double y1, double tx1, double ty1,
            double x2, double y2, double tx2, double ty2)
        {
            Vector2d p1 = new Vector2d(x1, y1), p2 = new Vector2d(x2, y2);
            var fit = new BiArcFit2(p1, new Vector2d(tx1, ty1), p2, new Vector2d(tx2, ty2));
            double tol = 1e-9 * p1.Distance(p2);
            Assert.True(fit.Curve1.SampleT(0).Distance(p1) < tol);
            Assert.True(fit.Curve2.SampleT(1).Distance(p2) < tol);
            Assert.True(fit.Curve1.SampleT(1).Distance(fit.Curve2.SampleT(0)) < tol);
        }

        [Fact]
        public void SplitCollapseResample_OpenCurve_KeepsItsEnd()
        {
            var a = Vector3d.Zero;
            var b = new Vector3d(1, 0, 0);
            var end = new Vector3d(1.01, 0, 0);
            var res = new CurveResampler().SplitCollapseResample(new DCurve3(new[] { a, b, end }, false), 10, 0.1);
            Assert.Equal(new[] { a, end }, res);

            var shortEnd = new Vector3d(0.03, 0, 0);
            res = new CurveResampler().SplitCollapseResample(
                new DCurve3(new[] { a, new Vector3d(0.01, 0, 0), shortEnd }, false), 10, 0.1);
            Assert.Equal(new[] { a, shortEnd }, res);
        }

        [Fact]
        public void Segment2_FastDistanceSquared_ShortSegment_MeasuresToTheSegment()
        {
            Vector2f af = new Vector2f(0, 0), bf = new Vector2f(2e-4f, 0), pf = new Vector2f(2e-4f, 1e-5f);
            Assert.True(Math.Abs(Segment2f.FastDistanceSquared(ref af, ref bf, ref pf) - 1e-10f) < 1e-14f);
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(2e-7, 0), p = new Vector2d(2e-7, 1e-8);
            Assert.True(Math.Abs(Segment2d.FastDistanceSquared(ref a, ref b, ref p) - 1e-16) < 1e-24);
            // a segment of length 0 is its point
            Assert.Equal(p.DistanceSquared(a), Segment2d.FastDistanceSquared(ref a, ref a, ref p));
        }

        static Vector3d[] Ring(int n, double r)
        {
            var v = new Vector3d[n];
            for (int i = 0; i < n; ++i)
                v[i] = new Vector3d(r * Math.Cos(2 * Math.PI * i / n), r * Math.Sin(2 * Math.PI * i / n), 0);
            return v;
        }

        [Fact]
        public void SplitCollapseResample_SmallClosedLoop_StaysALoop()
        {
            var ring = Ring(8, 0.01);
            var res = new CurveResampler().SplitCollapseResample(new DCurve3(ring, true), 10, 1);
            Assert.Equal(new[] { ring[0], ring[2], ring[4] }, res);
        }

        [Fact]
        public void ResampleSharpTurns_FlatThreshold_KeepsEndAndLoop()
        {
            var a = Vector3d.Zero;
            var b = new Vector3d(1, 0, 0);
            var c = new Vector3d(2, 0, 0);
            var open = new DCurve3(new[] { a, b, c }, false).ResampleSharpTurns(90, 170);
            Assert.Equal(new[] { a, c }, open.Vertices);

            var ring = Ring(64, 1);
            var loop = new DCurve3(ring, true).ResampleSharpTurns(90, 170);
            Assert.True(loop.Closed);
            Assert.Equal(3, loop.VertexCount);
            // three well spread vertices of the unit circle, not a sliver
            Assert.True((loop[1] - loop[0]).Cross(loop[2] - loop[0]).Length > 1.9);
        }

        [Theory]
        [InlineData(1.1, 2.3, 1.1, 2.3, 1.0, 1.0)]          // a constant curve
        [InlineData(-36, 97.8, 36.3, 30.9, 0.3, 0.7)]       // a cusp: triple control point
        public void GetCurvature_RoundingNoiseSpeed_IsZero(double px, double py, double qx, double qy, double w1, double w2)
        {
            var p = new Vector2d(px, py);
            var curve = new NURBSCurve2(4, new[] { p, p, p, new Vector2d(qx, qy) }, new[] { 1.0, w1, w2, 1.0 }, 3, false, true);
            Assert.Equal(0, curve.GetCurvature(0));
        }

        [Fact]
        public void GetCurvature_StationaryPointAtTheOrigin_IsZero()
        {
            // the straight line (t - c)^3 v: both derivatives vanish at t = c, where the curve is at the origin
            double c = 0.8907294880555615, d = 1 - c;
            var v = new Vector2d(0.09288776, -2.44787782);
            var curve = new BezierCurve2(3, new[] { -c * c * c * v, c * c * d * v, -c * d * d * v, d * d * d * v });
            Assert.Equal(0, curve.GetCurvature(c));
        }

        [Fact]
        public void ResampleSharpTurns_ClosedSquare_TreatsTheFirstCornerLikeTheOthers()
        {
            var v = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) };
            Assert.Equal(12, new DCurve3(v, true).ResampleSharpTurns().VertexCount);
        }

        [Fact]
        public void GetCurvature_UnderflowingSpeed_IsFinite()
        {
            var curve = new BezierCurve2(2, new[] { Vector2d.Zero, new Vector2d(1e-110, 0), new Vector2d(2e-110, 0) });
            Assert.Equal(0, curve.GetCurvature(0.5));
        }

        [Fact]
        public void SplitCollapseResample_OpenCurve_EndStaysWithinMaxEdge()
        {
            var v = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1.05, 0, 0) };
            // (without its last but one vertex the edge is too long, so it is split)
            Assert.Equal(new[] { v[0], new Vector3d(0.525, 0, 0), v[2] }, new CurveResampler().SplitCollapseResample(new DCurve3(v, false), 1, 0.1));
        }

        [Fact]
        public void ResampleSharpTurns_OpenCurve_AddsNothingBeyondItsEnds()
        {
            var v = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) };
            var res = new DCurve3(v, false).ResampleSharpTurns(180, 170);
            Assert.Equal(v[0], res[0]);
            Assert.Equal(v[2], res[res.VertexCount - 1]);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ChangedOperations3d_AreSimilarityInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);

            // nearly opposite directions of different length
            Vector3d from = new Vector3d(1, 2, 3), to = -2.5 * from + new Vector3d(1e-9, -2e-9, 0);
            Vector3d f = s.Scale * s.ApplyDirection(from), t = s.Scale * s.ApplyDirection(to);
            Quaterniond q = new Quaterniond(f.Normalized, t.Normalized);
            Assert.True((q * f.Normalized).Distance(t.Normalized) < 1e-6);
            Vector3d c = new Vector3d(2, -1, 1);
            Vector3d g = s.Scale * s.ApplyDirection(c);
            Assert.True(Math.Abs(MathUtil.VectorCot(f, g) - MathUtil.VectorCot(from, c)) < 1e-12);

            var open = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1.01, 0.002, 0) };
            var loop = new[] { new Vector3d(0, 0, 0), new Vector3d(0.01, 0, 0), new Vector3d(0.013, 0.007, 0),
                new Vector3d(0.004, 0.012, 0), new Vector3d(-0.003, 0.006, 0) };
            foreach (var (v, closed) in new[] { (open, false), (loop, true) }) {
                var moved = new DCurve3(Array.ConvertAll(v, s.Apply), closed);
                var expected = new CurveResampler().SplitCollapseResample(new DCurve3(v, closed), 10, 0.1);
                var actual = new CurveResampler().SplitCollapseResample(moved, s.ApplyLength(10), s.ApplyLength(0.1));
                AssertMapped(s, expected, actual);
                AssertMapped(s, new DCurve3(v, closed).ResampleSharpTurns(90, 100).Vertices, moved.ResampleSharpTurns(90, 100).Vertices);
            }
        }

        static void AssertMapped(Similarity s, IEnumerable<Vector3d> expected, IEnumerable<Vector3d> actual)
        {
            var e = expected.ToList();
            var a = actual.Select(s.Inverse).ToList();
            Assert.Equal(e.Count, a.Count);
            for (int i = 0; i < e.Count; ++i)
                Assert.True(e[i].Distance(a[i]) <= 8 * s.Resolution(1.1) + 1e-12, $"vertex {i}: {e[i]} vs {a[i]}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void ChangedOperations2d_AreSimilarityInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            double rel = 1e-6 + 1000 * s.Resolution(1e-3) / 1e-3;

            var v = new[] { Vector2d.Zero, new Vector2d(1e-3, 0), new Vector2d(1e-3, 1e-3) };
            var curve = new BezierCurve2(2, v);
            var moved = new BezierCurve2(2, Array.ConvertAll(v, s.Apply2d));
            double length = 0.3 * curve.GetTotalLength();
            Assert.True(Math.Abs(moved.GetTime(s.ApplyLength(length)) - curve.GetTime(length)) < rel);
            Assert.True(Math.Abs(moved.GetCurvature(0.4) * s.Scale / curve.GetCurvature(0.4) - 1) < rel);

            // a short arc
            Vector2d p1 = new Vector2d(0, 0), p2 = new Vector2d(2e-3, 3e-4);
            Vector2d t1 = new Vector2d(1, 0.4).Normalized, t2 = new Vector2d(1, -0.1).Normalized;
            Vector2d m1 = s.Apply2d(p1), m2 = s.Apply2d(p2);
            var fit = new BiArcFit2(m1, (s.Apply2d(t1) - s.Apply2d(Vector2d.Zero)).Normalized,
                m2, (s.Apply2d(t2) - s.Apply2d(Vector2d.Zero)).Normalized);
            double tol = rel * s.ApplyLength(2e-3);
            Assert.True(fit.Curve1.SampleT(0).Distance(m1) < tol);
            Assert.True(fit.Curve2.SampleT(1).Distance(m2) < tol);

            Vector2d a = s.Apply2d(p1), b = s.Apply2d(new Vector2d(2e-7, 0)), p = s.Apply2d(new Vector2d(2e-7, 1e-7));
            double d = Math.Sqrt(Segment2d.FastDistanceSquared(ref a, ref b, ref p)) / s.Scale;
            Assert.True(Math.Abs(d - 1e-7) < 8 * s.Resolution(1e-6) + 1e-15);
        }
    }
}
