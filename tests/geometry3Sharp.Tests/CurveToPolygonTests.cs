using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// From parametric curves to polygons (#3898): a closed curve that goes round once has an area at any spacing, no real point is taken for a repeated one, and a
    /// curve moved by a transform keeps its shape and length.
    /// </summary>
    public class CurveToPolygonTests
    {
        static List<Vector2d> Points(VectorArray2d samples)
        {
            return samples.AsVector2d().ToList();
        }

        static ParametricCurveSequence2 Sequence(bool closed, params IParametricCurve2d[] curves)
        {
            return new ParametricCurveSequence2(curves, closed);
        }

        static void Near(Vector2d expected, Vector2d actual, double tol = 1e-12)
        {
            Assert.True(expected.Distance(actual) <= tol, $"{actual}, expected {expected}");
        }

        // ------------------------------------------------------------------ small closed curves

        static NURBSCurve2 Drop()
        {
            // one span, from the origin back to it
            return new NURBSCurve2(4, new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(0, 2), new Vector2d(0, 0) }, new double[] { 1, 1, 1, 1 }, 3, false, true) { IsClosed = true };
        }

        public static IEnumerable<object[]> ClosedCurves()
        {
            yield return new object[] { "circle", new Circle2d(new Vector2d(3, 4), 1) };
            yield return new object[] { "ellipse", new Ellipse2d(Vector2d.Zero, 20, 2, 1) };
            yield return new object[] { "nurbs", Drop() };
            yield return new object[] { "circle in a sequence", Sequence(true, new Circle2d(Vector2d.Zero, 1)) };
            yield return new object[] { "full arc", Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 360)) };
            yield return new object[] { "two half circles", Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 180), new Arc2d(Vector2d.Zero, 1, 180, 360)) };
            yield return new object[] { "half circle and line", Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 180), new Segment2d(new Vector2d(-1, 0), new Vector2d(1, 0))) };
            var point = new Segment2d(new Vector2d(1, 0), new Vector2d(1, 0));
            yield return new object[] { "half circle and halves of its diameter", Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 180), new Segment2d(new Vector2d(-1, 0), Vector2d.Zero), new Segment2d(Vector2d.Zero, new Vector2d(1, 0))) };
            yield return new object[] { "full arc and a point", Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 360), point) };
            yield return new object[] { "half circles, a point and nothing", Sequence(true, Sequence(false), new Arc2d(Vector2d.Zero, 1, 0, 180), Sequence(true), new Arc2d(Vector2d.Zero, 1, 180, 360), point, Sequence(false)) };
            yield return new object[] { "half circle and halves of its diameter, in the UTM grid", Sequence(true, new Arc2d(new Vector2d(632117.25, 5712043.5), 1, 0, 180),
                new Segment2d(new Vector2d(632116.25, 5712043.5), new Vector2d(632117.25, 5712043.5)), new Segment2d(new Vector2d(632117.25, 5712043.5), new Vector2d(632118.25, 5712043.5))) };
            yield return new object[] { "nested", Sequence(true, Sequence(false, new Arc2d(Vector2d.Zero, 1, 0, 180), new Arc2d(Vector2d.Zero, 1, 180, 360))) };
        }

        // Spacings from far above the size of the curve to well below it.
        [Theory]
        [MemberData(nameof(ClosedCurves))]
        public void ClosedCurve_HasAreaAndNoRepeatedPoint_AtAnySpacing(string name, IParametricCurve2d curve)
        {
            foreach (double spacing in new[] { 1000, 5, 3.2, 1.9, 0.5, 0.01 }) {
                var solid = new PlanarSolid2d();
                solid.SetOuter(curve, false);
                Polygon2d p = solid.Convert(spacing, spacing, 0).Outer;
                Assert.True(p.VertexCount >= 3 && p.SignedArea > 0.1, $"{name}, spacing {spacing}: {p.VertexCount} vertices, area {p.SignedArea}");
                if (!(curve is NURBSCurve2)) { // it has no Reverse
                    IParametricCurve2d back = curve.Clone();
                    back.Reverse();
                    double area = new Polygon2d(CurveSampler2.AutoSample(back, spacing, spacing)).SignedArea;
                    Assert.True(area < -0.1, $"{name}, spacing {spacing}: reversed area {area}");
                }
                List<Vector2d> v = Points(CurveSampler2.AutoSample(curve, spacing, spacing));
                Assert.True(v.Count == p.VertexCount || spacing < 1, $"{name}, spacing {spacing}");
                for (int i = 0; i < v.Count && !name.Contains("point"); ++i) // the point is there twice, as its start and its end
                    Assert.True(v[i].Distance(v[(i + 1) % v.Count]) > 1e-9, $"{name}, spacing {spacing}: point {i} of {v.Count} repeated");
            }
        }

        [Fact]
        public void ClosedCurve_WithEnoughSamples_GetsNoMore()
        {
            var half = Sequence(true, new Arc2d(Vector2d.Zero, 1, 0, 180), new Segment2d(new Vector2d(-1, 0), new Vector2d(1, 0)));
            // the arc is pi long: 3 samples at spacing 1.5; the line gets its two ends only
            Assert.Equal(3, CurveSampler2.AutoSample(half, 1.5, 1).Count);
            var triangle = Sequence(true, new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)), new Segment2d(new Vector2d(1, 0), new Vector2d(0, 1)), new Segment2d(new Vector2d(0, 1), new Vector2d(0, 0)));
            Assert.Equal(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1) }, Points(CurveSampler2.AutoSample(triangle, 100, 100)).Select(p => new Vector2d(Math.Round(p.x, 12), Math.Round(p.y, 12))));
            Assert.Equal(3, CurveSampler2.SampleT(new Circle2d(1), 0.7).Count);
            Assert.Equal(3, CurveSampler2.SampleArcLen(new Circle2d(1), 5).Count);
            var twoSpans = new NURBSCurve2(5, new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2), new Vector2d(0, 0) }, new double[] { 1, 1, 1, 1, 1 }, 3, false, true) { IsClosed = true };
            Assert.Equal(4, CurveSampler2.AutoSample(twoSpans, 1000, 1000).Count);
            Assert.Equal(3, CurveSampler2.SampleNURBSHybrid(Drop(), 1000).Count);
            Assert.Equal(2, CurveSampler2.SampleArcLen(new Segment2d(Vector2d.Zero, Vector2d.AxisX), 5).Count);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Convert_SmallRoundHole_IsKept(bool clockwisePlate)
        {
            IParametricCurve2d outer = CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 40, 40));
            if (clockwisePlate) outer.Reverse();
            var solid = new PlanarSolid2d();
            solid.SetOuter(outer, clockwisePlate);
            solid.AddHole(new Circle2d(Vector2d.Zero, 1) { IsReversed = !clockwisePlate });
            GeneralPolygon2d poly = solid.Convert(5, 0.1, 0);
            Assert.Single(poly.Holes);
            Assert.True(poly.HoleArea > 1, $"hole area {poly.HoleArea}");
        }

        // ------------------------------------------------------------------ closed curves in a sequence

        // An open sequence with two parts holds its end, also if the last part is a circle.
        [Fact]
        public void NestedOpenSequence_JoinsTheNextPartOnce()
        {
            var p = new Vector2d(1, 0);
            var whole = new IParametricCurve2d[] { new Segment2d(new Vector2d(5, 0), p), new Circle2d(Vector2d.Zero, 1), new Segment2d(p, new Vector2d(5, 1)) };
            Assert.Equal(Points(CurveSampler2.AutoSample(Sequence(false, whole), 0.5, 1)), Points(CurveSampler2.AutoSample(Sequence(false, Sequence(false, whole[0], whole[1]), whole[2]), 0.5, 1)));
            var more = new Segment2d(new Vector2d(5, 1), new Vector2d(5, 3));
            Assert.Equal(Points(CurveSampler2.AutoSample(Sequence(false, whole[1], whole[2], more), 0.5, 1)), Points(CurveSampler2.AutoSample(Sequence(false, Sequence(false, whole[1], whole[2]), more), 0.5, 1)));
        }

        [Fact]
        public void SequenceOfOneCircle_HasTheSamplesOfTheCircle()
        {
            var circle = new Circle2d(new Vector2d(1, 2), 1);
            List<Vector2d> alone = Points(CurveSampler2.AutoSample(circle, 0.5, 0.1));
            Assert.Equal(alone, Points(CurveSampler2.AutoSample(Sequence(true, circle), 0.5, 0.1)));
            Assert.Equal(alone, Points(CurveSampler2.AutoSample(Sequence(true, Sequence(true, circle)), 0.5, 0.1)));
            Assert.Equal(alone, Points(CurveSampler2.AutoSample(Sequence(true, Sequence(false, circle)), 0.5, 0.1)));
            Assert.Equal(alone, Points(CurveSampler2.AutoSample(Sequence(true, Sequence(false, Sequence(true), Sequence(false, circle), Sequence(false, Sequence(true)))), 0.5, 0.1)));
        }

        // A line to a circle, round it, and on from the same point: every side of the circle is there, the last one too.
        [Theory]
        [InlineData(true, false)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        [InlineData(false, true)]
        public void OpenSequenceWithACircle_GoesAllTheWayRound(bool circleLast, bool nested)
        {
            IParametricCurve2d circle = new Circle2d(Vector2d.Zero, 1);
            if (nested) circle = Sequence(false, circle);
            var p = new Vector2d(1, 0);
            var curves = new List<IParametricCurve2d> { new Segment2d(new Vector2d(5, 0), p), circle };
            if (!circleLast) curves.Add(new Segment2d(p, new Vector2d(5, 1)));
            List<Vector2d> v = Points(CurveSampler2.AutoSample(Sequence(false, curves.ToArray()), 0.5, 0.1));
            int n = CurveSampler2.SampleArcLen(new Circle2d(1), 0.5).Count;
            int first = v.FindIndex(q => q.Distance(p) < 1e-9), last = v.FindLastIndex(q => q.Distance(p) < 1e-9);
            Assert.Equal(n, last - first);
            for (int i = first; i < last; ++i)
                Assert.Equal(2 * Math.Sin(Math.PI / n), v[i].Distance(v[i + 1]), 9);
            Near(circleLast ? p : new Vector2d(5, 1), v[v.Count - 1]);
            Near(new Vector2d(5, 0), v[0]);
        }

        [Fact]
        public void CircleInASequence_HasThreePointsAtAnySpacing()
        {
            List<Vector2d> v = Points(CurveSampler2.AutoSample(Sequence(false, new Segment2d(new Vector2d(5, 0), new Vector2d(1, 0)), new Circle2d(Vector2d.Zero, 1)), 1000, 1000));
            Assert.Equal(5, v.Count); // the start of the line, three on the circle and its start again
        }

        // A part without curves changes nothing, wherever it is.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void EmptyPart_IsLeftOut(bool emptyIsClosed)
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(1, 0), c = new Vector2d(0, 1);
            foreach (bool closed in new[] { true, false }) {
                List<IParametricCurve2d> parts() { return new List<IParametricCurve2d> { new Segment2d(a, b), new Segment2d(b, c), new Segment2d(c, a) }; }
                List<Vector2d> expected = Points(CurveSampler2.AutoSample(Sequence(closed, parts().ToArray()), 10, 10));
                Assert.Equal(closed ? 3 : 4, expected.Count);
                for (int at = 0; at <= 3; ++at) {
                    List<IParametricCurve2d> p = parts();
                    p.Insert(at, Sequence(emptyIsClosed));
                    Assert.Equal(expected, Points(CurveSampler2.AutoSample(Sequence(closed, p.ToArray()), 10, 10)));
                }
            }
        }

        // A millimetre in the UTM grid: the area of the points on a line is rounding, far above that of a line near the origin.
        [Fact]
        public void SmallHalfCircleFarFromTheOrigin_HasArea()
        {
            const double r = 0.001;
            var c = new Vector2d(632117.25, 5712043.5);
            for (int deg = 0; deg < 360; deg += 10) {
                var arc = new Arc2d(c, r, deg, deg + 180);
                double area = new Polygon2d(CurveSampler2.AutoSample(Sequence(true, arc, new Segment2d(arc.P1, c), new Segment2d(c, arc.P0)), 1, 1)).SignedArea;
                Assert.True(area > 0.9 * r * r, $"{deg}: {area}");
            }
        }

        [Fact]
        public void OpenHalfCircle_KeepsItsTwoEnds()
        {
            Assert.Equal(2, CurveSampler2.AutoSample(Sequence(false, new Arc2d(Vector2d.Zero, 1, 0, 180)), 100, 1).Count);
        }

        [Fact]
        public void FlatClosedCurve_GetsNoMorePoints()
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(1, 2);
            Assert.Equal(new[] { a, b }, Points(CurveSampler2.AutoSample(Sequence(true, new Segment2d(a, b), new Segment2d(b, a)), 10, 10)).Select(p => new Vector2d(Math.Round(p.x, 12), Math.Round(p.y, 12))));
        }

        [Fact]
        public void CircleAloneInAnOpenSequence_DoesNotRepeatItsStart()
        {
            var circle = new Circle2d(Vector2d.Zero, 1);
            Assert.Equal(Points(CurveSampler2.AutoSample(circle, 0.5, 1)), Points(CurveSampler2.AutoSample(Sequence(false, circle), 0.5, 1)));
        }

        [Fact]
        public void EmptySequence_HasNoSamples()
        {
            Assert.Equal(0, CurveSampler2.AutoSample(Sequence(false), 1, 1).Count);
            Assert.Equal(0, CurveSampler2.AutoSample(Sequence(true), 1, 1).Count);
        }

        // ------------------------------------------------------------------ very short curves

        [Fact]
        public void VeryShortCurve_IsSampledLikeALongOne()
        {
            var c = new Vector2d(1, 5e-9);
            var seq = Sequence(false, new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)), new Segment2d(new Vector2d(1, 0), c));
            List<Vector2d> v = Points(CurveSampler2.AutoSample(seq, 0.5, 0.5));
            Near(c, v[v.Count - 1], 1e-15);

            v = Points(CurveSampler2.SampleArcLen(Sequence(false, new Segment2d(Vector2d.Zero, new Vector2d(5e-9, 0))), 0.9e-9));
            Assert.Equal(6, v.Count);
            Near(new Vector2d(5e-9, 0), v[5], 1e-20);

            var arc = new Arc2d(Vector2d.Zero, 1e-17, 0, 90); // shorter than the double epsilon
            Near(new Vector2d(0, 1e-17), arc.SampleArcLength(arc.ArcLength), 1e-30);
        }

        [Fact]
        public void CurveWithoutLength_IsItsPoint()
        {
            var p = new Vector2d(3, 4);
            foreach (IParametricCurve2d curve in new IParametricCurve2d[] { new Segment2d(p, p), new Circle2d(p, 0), new Arc2d(p, 0, 0, 90), new Arc2d(p - Vector2d.AxisX, 1, 0, 0) })
                Assert.All(Points(CurveSampler2.AutoSample(curve, 0.5, 0.5)), v => Near(p, v));
            Near(p, new Arc2d(p, 0, 0, 90).SampleArcLength(0));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AutoSample_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            Func<Similarity, double, List<Vector2d>> sample = (t, spacing) => {
                double deg = t.Angle2d * MathUtil.Rad2Deg;
                Vector2d a = t.Apply2d(new Vector2d(1, 0)), b = t.Apply2d(new Vector2d(-1, 0)), c = t.Apply2d(Vector2d.Zero);
                return Points(CurveSampler2.AutoSample(Sequence(true, new Arc2d(c, t.Scale, deg, 180 + deg), new Segment2d(b, a)), spacing * t.Scale, 0.1));
            };
            foreach (double spacing in new[] { 0.3, 10 }) {
                List<Vector2d> reference = sample(Similarity.Identity, spacing), moved = sample(s, spacing);
                Assert.Equal(reference.Count, moved.Count);
                for (int i = 0; i < reference.Count; ++i)
                    Near(s.Apply2d(reference[i]), moved[i], s.IsExact ? 0 : 64 * s.Scale * s.Resolution(4));
            }
        }

        // ------------------------------------------------------------------ transforms

        public static IEnumerable<object[]> Transforms()
        {
            yield return new object[] { "half turn as a scale", new TransformSequence2().Scale(new Vector2d(-1, -1)), 1.0 };
            yield return new object[] { "mirror x", new TransformSequence2().Scale(new Vector2d(-1, 1)), 1.0 };
            yield return new object[] { "mirror y, twice the size, about a point", new TransformSequence2().Scale(new Vector2d(2, -2), new Vector2d(3, 1)), 2.0 };
            yield return new object[] { "shift", new TransformSequence2().Translation(10, 10), 1.0 };
            yield return new object[] { "turn", new TransformSequence2().RotationDeg(33, new Vector2d(1, 1)), 1.0 };
            yield return new object[] { "nested", new TransformSequence2().Append(new TransformSequence2().Scale(new Vector2d(-3, 3)).RotationDeg(100)).Scale(new Vector2d(-0.5, -0.5)), 1.5 };
        }

        // The image of a curve passes through the images of its points, in the same order.
        [Theory]
        [MemberData(nameof(Transforms))]
        public void Transform_MapsThePointsAndTheLength(string name, TransformSequence2 xform, double scale)
        {
            var arcs = new[] { new Arc2d(new Vector2d(1, 2), 2, 0, 360), new Arc2d(new Vector2d(1, 2), 2, 30, 390), new Arc2d(Vector2d.Zero, 1, 20, 740), new Arc2d(Vector2d.Zero, 1, 45, 45), new Arc2d(Vector2d.Zero, 1, 0, -450), new Arc2d(Vector2d.Zero, 1, 400, 10),
                new Arc2d(Vector2d.Zero, 1, 170, 200), new Arc2d(Vector2d.Zero, 1, 10, 359), new Arc2d(Vector2d.Zero, 1, 0, 360) { IsReversed = true }, new Arc2d(Vector2d.Zero, 1, -90, 100) { IsReversed = true } };
            var curves = new List<IParametricCurve2d>(arcs) { new Segment2d(new Vector2d(1, 0), new Vector2d(3, 1)), new Ellipse2d(new Vector2d(1, 1), 30, 3, 1),
                new Circle2d(new Vector2d(5, 0), 1), new Circle2d(new Vector2d(5, 0), 0.25) { IsReversed = true },
                new Arc2d(Vector2d.Zero, 1, 0, 90) { AngleEndDeg = -30 },
                new EllipseArc2d(new Vector2d(1, 1), 30, 3, 1, 10, 200), new EllipseArc2d(new Vector2d(1, 1), 30, 3, 1, 10, -400), new EllipseArc2d(new Vector2d(1, 1), 30, 3, 1, 10, 20) { AngleEndDeg = -40 } };
            curves.Add(Sequence(false, new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)), new Arc2d(new Vector2d(1, 1), 1, 270, 360)));
            foreach (IParametricCurve2d curve in curves) {
                IParametricCurve2d moved = curve.Clone();
                for (int i = 0; i <= 12; ++i)
                    Assert.Equal(curve.SampleT(i / 12.0 * curve.ParamLength), moved.SampleT(i / 12.0 * curve.ParamLength));
                moved.Transform(xform);
                for (int i = 0; i <= 12; ++i) {
                    double t = i / 12.0 * curve.ParamLength;
                    Vector2d expected = xform.TransformP(curve.SampleT(t));
                    Assert.True(expected.Distance(moved.SampleT(t)) < 1e-9, $"{name}, {curve.GetType().Name} at {t}: {moved.SampleT(t)}, expected {expected}");
                }
                if (curve.HasArcLength)
                    Assert.Equal(scale * curve.ArcLength, moved.ArcLength, 9);
            }
        }

        // The circle still starts where the line before it ends.
        [Theory]
        [MemberData(nameof(Transforms))]
        public void Transform_CircleInASequence_StaysJoined(string name, TransformSequence2 xform, double scale)
        {
            foreach (bool reversed in new[] { false, true }) {
                var p = new Vector2d(1, 0);
                ParametricCurveSequence2 path = Sequence(false, new Segment2d(new Vector2d(5, 0), p), new Circle2d(Vector2d.Zero, 1) { IsReversed = reversed }, new Segment2d(p, new Vector2d(5, 1)));
                List<Vector2d> expected = Points(CurveSampler2.AutoSample(path, 0.5, 1)).Select(xform.TransformP).ToList();
                path.Transform(xform);
                List<Vector2d> v = Points(CurveSampler2.AutoSample(path, 0.5 * scale, 1));
                Assert.True(expected.Count == v.Count, name);
                for (int i = 0; i < v.Count; ++i)
                    Near(expected[i], v[i], 1e-12 * 100);
            }
        }

        [Fact]
        public void Transform_SmallCircleFarFromTheOrigin_KeepsItsStart()
        {
            var circle = new Circle2d(new Vector2d(632117.25, 5712043.5), 1e-6);
            circle.Transform(new TransformSequence2().RotationDeg(33, circle.Center));
            Vector2d tangent = new Vector2d(-Math.Sin(33 * MathUtil.Deg2Rad), Math.Cos(33 * MathUtil.Deg2Rad));
            Assert.InRange(circle.TangentT(0).Distance(tangent), 0, 1e-8);
            Assert.InRange(((Circle2d)circle.Clone()).TangentT(0).Distance(tangent), 0, 1e-8);
        }

        // "use cw orientation" is IsReversed: the angles themselves always run counter-clockwise from start to end.
        [Theory]
        [InlineData(400, 10, 330)]
        [InlineData(0, -450, 270)]
        [InlineData(720, 90, 90)]
        [InlineData(90, 0, 270)]
        [InlineData(360, 0, 0)]
        [InlineData(720, 0, 0)]
        public void Arc_FromAHigherToALowerAngle_RunsCounterClockwise(double start, double end, double sweep)
        {
            var arc = new Arc2d(Vector2d.Zero, 1, start, end);
            Assert.Equal(sweep * MathUtil.Deg2Rad, arc.ArcLength, 12);
            foreach (EllipseArc2d e in new[] { new EllipseArc2d(Vector2d.Zero, 0, 1, 1, start, end), new EllipseArc2d(Vector2d.Zero, Vector2d.AxisX, Vector2d.AxisY, Vector2d.One, start, end) })
                Assert.Equal(sweep, e.AngleEndDeg - e.AngleStartDeg);
        }

        // Its ends can come out in the wrong order: that is no reason for a full turn or a negative length.
        [Fact]
        public void Transform_ArcOfAlmostNoLength_StaysShort()
        {
            for (double deg = -200; deg <= 200; deg += 0.37)
                foreach (double sweep in new[] { 8e-15, 1.5e-14, 3e-14 }) {
                    var arc = new Arc2d(new Vector2d(1, 2), 1, 45, 45 + sweep);
                    arc.Transform(new TransformSequence2().RotationDeg(deg).Translation(100.1, 0.7));
                    Assert.True(arc.ArcLength >= 0 && arc.ArcLength < 1e-10, $"{deg}: {arc.ArcLength}");
                }
        }

        [Fact]
        public void TransformScalar_KeepsTheSign()
        {
            var xform = new TransformSequence2().Scale(new Vector2d(-2, 2)).Scale(new Vector2d(-3, -3), Vector2d.AxisX);
            Assert.Equal(6.0, xform.TransformScalar(1));
            Assert.Equal(-6.0, xform.TransformScalar(-1));
        }
    }
}
