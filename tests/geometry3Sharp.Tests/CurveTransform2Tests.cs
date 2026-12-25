using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ITransform2 on 2D curves (#3930, R11): a scale that differs in x and y gave circles, arcs, ellipses and segments of a wrong size and
    /// direction, because their sizes were scaled with the x scale only. The judge is the transform of the points: the transformed curve
    /// must run through the transformed points of the curve. (The tests that need no new members are in StretchedCurve2Tests.)
    /// </summary>
    public class CurveTransform2Tests
    {
        // an ITransform2 of a user, with the exact linear part [xx xy; yx yy]; it reads TransformN as the transform of a normal
        sealed class Affine : ITransform2
        {
            public double xx = 1, xy, yx, yy = 1;
            public Vector2d move;
            public Vector2d TransformP(Vector2d p) => new Vector2d(xx * p.x + xy * p.y + move.x, yx * p.x + yy * p.y + move.y);
            public Vector2d TransformN(Vector2d n) => new Vector2d(yy * n.x - yx * n.y, xx * n.y - xy * n.x).Normalized;
            public double TransformScalar(double s) => s * Math.Sqrt(Math.Abs(xx * yy - xy * yx));
        }

        static Vector2d V(double x, double y) => new Vector2d(x, y);

        static readonly (string name, ITransform2 xform)[] Stretches = {
            ("stretch x", new TransformSequence2().Scale(V(3, 1))),
            ("stretch y", new TransformSequence2().Scale(V(1, 3))),
            ("mirror and stretch", new TransformSequence2().Scale(V(-2, 0.5))),
            ("about a point", new TransformSequence2().Scale(V(2, 0.7), V(5, -3))),
            ("skew", new TransformSequence2().RotationDeg(30).Scale(V(2, 1)).RotationDeg(20).Translation(4, 5)),
            ("skew and mirror", new TransformSequence2().RotationDeg(-70).Scale(V(0.1, -4)).RotationDeg(10)),
            ("nested", new TransformSequence2().RotationDeg(45).Append(new TransformSequence2().Scale(V(1, 0.01)))),
            ("user", new Affine() { xx = 1, xy = 0.5, yx = -0.25, yy = 2, move = V(1e3, -2e3) }),
            ("map coordinates", new TransformSequence2().Scale(V(1e-3, 2e-3)).Translation(632117.25, 5712043.5)),
        };
        static readonly (string name, ITransform2 xform)[] SameShape = {
            ("move", new TransformSequence2().Translation(3, 4)),
            ("scale", new TransformSequence2().Scale(V(2.5, 2.5), V(1, 1))),
            ("turn and mirror", new TransformSequence2().RotationDeg(33).Scale(V(-1, 1))),
            // each part stretches, both together don't
            ("stretch twice", new TransformSequence2().Scale(V(2, 1)).RotationDeg(90).Scale(V(2, 1))),
            // far pivot, and small scale far out
            ("turn about a far point", new TransformSequence2().RotationDeg(50, V(3e7, 5e7))),
            ("tiny, far out", new TransformSequence2().Scale(V(1e-9, 1e-9)).Translation(1e6, 1e6)),
        };

        static IParametricCurve2d[] Curves() => new IParametricCurve2d[] {
            new Circle2d(V(1, 2), 3), new Circle2d(V(1, 2), 3) { IsReversed = true },
            new Ellipse2d(V(-2, 1), 25, 4, 1.5), new Ellipse2d(V(-2, 1), 80, 0.5, 3) { IsReversed = true },
            new Ellipse2d(V(0, 1), V(1, 0), V(0, -1), 2, 1),
            new Segment2d(V(0, 0), V(0, 2)), new Segment2d(V(-1, 3), V(4, -2)),
            new Arc2d(V(1, 0), 2, 30, 200), new Arc2d(V(1, 0), 2, -100, 20) { IsReversed = true }, new Arc2d(V(1, 0), 2, 10, 370),
            new Arc2d(V(1, 0), 2, 10, 50) { AngleEndDeg = -100 },       // set below the start: runs clockwise
            new EllipseArc2d(V(3, 1), 15, 4, 1, 20, 300), new EllipseArc2d(V(3, 1), 15, 1, 4, -300, -20) { IsReversed = true },
            new EllipseArc2d(V(3, 1), V(0, 1), V(1, 0), V(2, 3), 100, 460), new EllipseArc2d(V(3, 1), 0, 2, 1, 400, 1200),
        };

        static bool IsArc(IParametricCurve2d c) => c is Arc2d || c is EllipseArc2d;

        /// <summary> The curve runs through the images of the points of the old one (same parameter, or for arcs, whose parameter is an angle, in the same order) </summary>
        static void CheckFollows(string what, IParametricCurve2d old, ITransform2 xform, IParametricCurve2d now)
        {
            double size = 0;
            for (int i = 0; i <= 20; ++i) {
                Vector2d p = xform.TransformP(old.SampleT(i / 20.0));
                size = Math.Max(size, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
            }
            double tol = 1e-13 * (size + 20);
            if (what.Contains("far point"))
                tol = 1e-7;     // coordinates of 5e7 on the way
            for (int i = 0; i <= 20; ++i) {
                double t = i / 20.0;
                if (IsArc(old) == false || i == 0 || i == 20)
                    Assert.True(now.SampleT(t).Distance(xform.TransformP(old.SampleT(t))) <= tol, $"{what} {old.GetType().Name} at {t}: {now.SampleT(t)} instead of {xform.TransformP(old.SampleT(t))}");
            }
            if (IsArc(old) == false)
                return;

            // the parameter of the old arc for each point of the new one, by bisection on the total turn seen from the centre
            (double a, double turn) polar(IParametricCurve2d c, Vector2d centre, Func<Vector2d, Vector2d> map)
            {
                double turn = 0, start = 0; Vector2d last = Vector2d.Zero;
                for (int i = 0; i <= 720; ++i) {
                    Vector2d d = map(c.SampleT(i / 720.0)) - centre;
                    if (i == 0) start = Math.Atan2(d.y, d.x);
                    else turn += Math.Atan2(last.x * d.y - last.y * d.x, last.Dot(d));
                    last = d;
                }
                return (start, turn);
            }
            Vector2d oldCentre = (old is Arc2d a0) ? a0.Center : ((EllipseArc2d)old).Center;
            Vector2d newCentre = (now is Arc2d a1) ? a1.Center : ((EllipseArc2d)now).Center;
            var expected = polar(old, xform.TransformP(oldCentre), xform.TransformP);
            var actual = polar(now, newCentre, p => p);
            Vector2d newExtent = (now is Arc2d a3) ? V(a3.Radius, a3.Radius) : ((EllipseArc2d)now).Extent;
            Assert.True(Math.Abs(expected.turn - actual.turn) < 1e-9 + 10 * tol / Math.Min(newExtent.x, newExtent.y), $"{what} {old.GetType().Name}: runs through {actual.turn} instead of {expected.turn}");
            // and every point is on the image of the full ellipse
            Ellipse2d full = (old is Arc2d a2) ? new Circle2d(a2.Center, a2.Radius).ToEllipse()
                : new Ellipse2d(oldCentre, ((EllipseArc2d)old).Axis0, ((EllipseArc2d)old).Axis1, ((EllipseArc2d)old).Extent);
            Vector2d ex = xform.TransformP(oldCentre + full.Extent.x * full.Axis0) - newCentre, ey = xform.TransformP(oldCentre + full.Extent.y * full.Axis1) - newCentre;
            double det = ex.x * ey.y - ex.y * ey.x;
            for (int i = 0; i <= 40; ++i) {
                Vector2d d = now.SampleT(i / 40.0) - newCentre;
                double u = (d.x * ey.y - d.y * ey.x) / det, v = (ex.x * d.y - ex.y * d.x) / det;
                Assert.True(Math.Abs(u * u + v * v - 1) <= 1e-9 + 100 * tol / Math.Min(newExtent.x, newExtent.y), $"{what} {old.GetType().Name}: off the ellipse, {u * u + v * v}");
            }
        }

        static void CheckAxes(string what, IParametricCurve2d c)
        {
            if (!(c is Ellipse2d) && !(c is EllipseArc2d))
                return;
            var (axis0, axis1, extent) = c is Ellipse2d e ? (e.Axis0, e.Axis1, e.Extent) : (((EllipseArc2d)c).Axis0, ((EllipseArc2d)c).Axis1, ((EllipseArc2d)c).Extent);
            Assert.True(axis0.IsNormalized && axis1.IsNormalized && Math.Abs(axis0.Dot(axis1)) < 1e-15 && extent.x > 0 && extent.y > 0, $"{what}: axes {axis0}, {axis1}, extent {extent}");
        }

        [Fact]
        public void Stretch_CurveFollowsItsPoints()
        {
            foreach (var (name, xform) in Stretches) {
                foreach (IParametricCurve2d c in Curves()) {
                    IParametricCurve2d old = c.Clone(), now = CurveUtils2.TransformCurve(c, xform);
                    CheckFollows(name, old, xform, now);
                    CheckAxes(name, now);
                    if (now is EllipseArc2d arc) {      // full turns stay full turns
                        double sweep = (old is Arc2d a) ? a.AngleEndDeg - a.AngleStartDeg : ((EllipseArc2d)old).AngleEndDeg - ((EllipseArc2d)old).AngleStartDeg;
                        Assert.True(sweep % 360 != 0 || arc.AngleEndDeg == arc.AngleStartDeg + sweep, name);
                    }
                    // a second transform, of the result and of a copy of it
                    var back = new TransformSequence2().RotationDeg(12).Scale(V(0.5, 1.5));
                    IParametricCurve2d copy = now.Clone(), again = CurveUtils2.TransformCurve(copy, back);
                    CheckFollows(name + ", again", now is Segment2d || now is EllipseArc2d || now is Ellipse2d ? now.Clone() : now, back, CurveUtils2.TransformCurve(now, back));
                    Assert.Equal(now.SampleT(0.3), again.SampleT(0.3));
                }
            }
        }

        [Fact]
        public void SameShape_CurveFollowsItsPoints_AndKeepsItsType()
        {
            foreach (var (name, xform) in SameShape) {
                foreach (IParametricCurve2d c in Curves()) {
                    IParametricCurve2d old = c.Clone(), now = CurveUtils2.TransformCurve(c, xform);
                    Assert.Same(c, now);
                    CheckFollows(name, old, xform, now);
                }
            }
        }

        [Fact]
        public void Circle_RoundingIsNoStretch()
        {
            // moves, turns and even scales far out or at tiny sizes: rounded, but the circle stays a circle
            const double far = 1e10;
            foreach (double angle in new[] { 0.5, 1, 2, 2.3, 2.7, 3, 4, 5 }) {
                double c = Math.Cos(angle), s = Math.Sin(angle), radius = angle < 1 ? 1 : angle == 1 ? 0 : angle < 3 ? 0.01 : far;
                var there_and_back = new TransformSequence2().Translation(far, far).RotationRad(angle).Translation(-far * (c - s), -far * (s + c));
                foreach (Vector2d centre in new[] { V(0, 0), V(1, 2) }) {
                    var circle = new Circle2d(centre, radius);
                    circle.Transform(there_and_back);
                    Assert.Equal(radius, circle.Radius);
                    Assert.True(circle.Center.Distance(V(c * centre.x - s * centre.y, s * centre.x + c * centre.y)) < 1e-5);
                }
            }
            foreach (double radius in new[] { 0, 1.15e-6 }) {
                var circle = new Circle2d(Vector2d.Zero, radius);
                circle.Transform(new TransformSequence2().Scale(V(3e-4, 3e-4)).Translation(632117.25, 5712043.5));
                Assert.Equal(3e-4 * radius, circle.Radius);
            }
            // smaller than the rounding of the new coordinates
            var vanishing = new Circle2d(Vector2d.Zero, 1);
            vanishing.Transform(new TransformSequence2().Scale(V(1e-17, 1e-17)).Translation(632, 577));
            Assert.Equal(1e-17, vanishing.Radius);
            var tiny = new Circle2d(V(632117.25, 5712043.5), 1.37e-10);
            tiny.Transform(new TransformSequence2().Translation(-632117.25, -5712043.5));
            Assert.True(tiny.Radius == 1.37e-10 && tiny.Center == Vector2d.Zero);
        }

        // a map correction: (x + iy) + k (x + iy)^2, which locally keeps shapes, optionally with a stretch before
        sealed class Warp : ITransform2
        {
            public double k, stretch = 1;
            public Vector2d TransformP(Vector2d p) { double x = stretch * p.x, y = p.y; return new Vector2d(x + k * (x * x - y * y), y + 2 * k * x * y); }
            public Vector2d TransformN(Vector2d n) => new Vector2d(stretch * n.x, n.y).Normalized;
            public double TransformScalar(double s) => s;
        }

        [Fact]
        public void CurvedTransform_IsMeasuredAtTheCurve()
        {
            foreach (double k in new[] { 1e-10, 1e-12, 1e-14 }) {
                foreach (Vector2d centre in new[] { V(10, 20), V(1000, 2000), V(500000, 5700000) }) {
                    foreach (double size in new[] { 1e-3, 10 }) {
                        var warp = new Warp() { k = k };
                        double scale = (V(1 + 2 * k * centre.x, 2 * k * centre.y)).Length;      // |derivative|
                        var circle = new Circle2d(centre, size);
                        circle.Transform(warp);
                        Assert.Equal(warp.TransformP(centre), circle.Center);
                        Assert.True(Math.Abs(circle.Radius / size - scale) < 1.1e-6, $"{k} {centre} {size}: {circle.Radius}");
                        if (Math.Abs(scale - 1) < 5e-7)
                            Assert.Equal(size, circle.Radius);      // as the transform says

                        // with a stretch the curve has the directions and sizes at its centre
                        warp.stretch = 3;
                        double error = 3e-6 * size + 1e-8 + 20 * k * size * size;
                        var segment = new Segment2d(centre, centre + V(size, size));
                        Vector2d p0 = warp.TransformP(segment.P0), p1 = warp.TransformP(segment.P1);
                        segment.Transform(warp);
                        Assert.True(segment.P0.Distance(p0) < error && segment.P1.Distance(p1) < error, $"{k} {centre} {size}: {segment.P0} {p0}");
                        var ellipse = Assert.IsType<Ellipse2d>(CurveUtils2.TransformCurve(new Circle2d(centre, size), warp));
                        for (int i = 0; i < 8; ++i)
                            Assert.True(ellipse.SampleT(i / 8.0).Distance(warp.TransformP(new Circle2d(centre, size).SampleT(i / 8.0))) < error, $"{k} {centre} {size} {i}: {ellipse.SampleT(i / 8.0).Distance(warp.TransformP(new Circle2d(centre, size).SampleT(i / 8.0)))} {error}");
                    }
                }
            }
        }

        // moves and turns, points in single precision
        sealed class FloatMotion : ITransform2
        {
            public double angle, scale = 1; public Vector2d move;
            public Vector2d TransformP(Vector2d p) => (Vector2d)(Vector2f)(scale * (new Matrix2d(angle) * p) + move);
            public Vector2d TransformN(Vector2d n) => new Matrix2d(angle) * n;
            public double TransformScalar(double s) => scale * s;
        }

        [Fact]
        public void FloatTransform_KeepsShapes()
        {
            var random = new Random(4);
            for (int i = 0; i < 2000; ++i) {
                double far = Math.Pow(10, 7 * random.NextDouble()), size = Math.Pow(10, 4 * random.NextDouble() - 3);
                Vector2d centre = far * V(random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                var motion = new FloatMotion() { angle = 6 * random.NextDouble(), scale = i % 2 == 0 ? 1 : Math.Pow(10, 4 * random.NextDouble() - 2), move = far * V(random.NextDouble() - 0.5, i % 3) };
                var circle = new Circle2d(centre, size);
                circle.Transform(motion);
                Assert.Equal(motion.scale * size, circle.Radius);
                var segment = new Segment2d(centre, V(0, 1), size);
                segment.Transform(motion);
                Assert.Equal(motion.scale * size, segment.Extent);
                var ellipse = new Ellipse2d(centre, 0, size, 2 * size);
                ellipse.Transform(motion);
                Assert.Equal(motion.scale * V(size, 2 * size), ellipse.Extent);
                Assert.Equal(motion.TransformN(V(1, 0)), ellipse.Axis0);
            }
        }

        // stretches x by 1 + stretch near x0, but not over long distances
        sealed class Wave : ITransform2
        {
            public double x0, stretch = 0.5, length = 1;
            public Vector2d TransformP(Vector2d p) => new Vector2d(p.x + stretch * length * Math.Sin((p.x - x0) / length), p.y);
            public Vector2d TransformN(Vector2d n) => n;
            public double TransformScalar(double s) => s;
        }

        [Fact]
        public void LocalStretch_IsSeen()
        {
            // also if 2^20 radii are whole waves, where nothing of the stretch is seen
            foreach (double radius in new[] { 0.01, 2 * Math.PI * 1000 / (1 << 20) }) {
                Assert.Throws<InvalidOperationException>(() => new Circle2d(Vector2d.Zero, radius).Transform(new Wave()));
                var ellipse = Assert.IsType<Ellipse2d>(CurveUtils2.TransformCurve(new Circle2d(Vector2d.Zero, radius), new Wave()));
                Assert.True(ellipse.Extent.EpsilonEqual(V(1.5 * radius, radius), 1e-6));
            }
            // a small stretch of a small circle far out
            var wave = new Wave() { x0 = 632117.25, stretch = 0.005, length = 1e5 };
            var small = Assert.IsType<Ellipse2d>(CurveUtils2.TransformCurve(new Circle2d(V(632117.25, 5712043.5), 1), wave));
            Assert.True(small.Extent.EpsilonEqual(V(1.005, 1), 1e-6));
            // little is still a stretch
            Assert.Throws<InvalidOperationException>(() => new Circle2d(V(1, 2), 1).Transform(new TransformSequence2().Scale(V(1.00001, 1))));
        }

        [Fact]
        public void ExtremeSizes()
        {
            foreach (double size in new[] { 1e-200, 1e-160, 1e160, 1e200 }) {
                var ellipse = new Ellipse2d(Vector2d.Zero, 0, 2 * size, 3 * size);
                ellipse.Transform(new TransformSequence2().Scale(V(5, 1)));
                Assert.True((ellipse.Extent / size).EpsilonEqual(V(10, 3), 1e-14), $"{size}: {ellipse.Extent}");
            }
            // an arc that was flat before has no angles to convert
            var flat = new EllipseArc2d(V(1, 1), 0, 0, 1, 10, 50);
            flat.Transform(new TransformSequence2().Scale(V(2, 1)));
            Assert.True(flat.Center == V(2, 1) && flat.Extent == V(0, 1) && flat.AngleStartDeg == 10 && flat.AngleEndDeg == 50);
        }

        [Fact]
        public void Point_TakesEveryTransform()
        {
            var circle = new Circle2d(V(1, 2), 0);
            circle.Transform(new TransformSequence2().Scale(V(3, 5)));
            Assert.True(circle.Center == V(3, 10) && circle.Radius == 0);
        }

        [Fact]
        public void CircleAndArc_RefuseAStretch_AndStayAsTheyWere()
        {
            var stretch = new TransformSequence2().Scale(V(2, 1));
            var circle = new Circle2d(V(1, 2), 3);
            Assert.Contains("ToEllipse", Assert.Throws<InvalidOperationException>(() => circle.Transform(stretch)).Message);
            Assert.True(circle.Center == V(1, 2) && circle.Radius == 3 && circle.SampleT(0) == V(4, 2));
            var arc = new Arc2d(V(1, 2), 3, 10, 50);
            Assert.Contains("ToEllipseArc", Assert.Throws<InvalidOperationException>(() => arc.Transform(stretch)).Message);
            Assert.True(arc.Center == V(1, 2) && arc.Radius == 3 && arc.AngleStartDeg == 10 && arc.AngleEndDeg == 50);
            // an arc of an ellipse can't be flat: its angles would not say which part of the line it covers
            var flat = new EllipseArc2d(V(1, 2), 10, 3, 1, 10, 50);
            Assert.Throws<InvalidOperationException>(() => flat.Transform(new TransformSequence2().Scale(V(1, 0))));
            Assert.True(flat.Center == V(1, 2) && flat.Extent == V(3, 1) && flat.AngleStartDeg == 10);
        }

        [Fact]
        public void SequenceAndComplex_ReplaceCirclesAndArcs()
        {
            var stretch = new TransformSequence2().RotationDeg(20).Scale(V(2, 1));
            // a slot: two lines and two half circles, closed
            IParametricCurve2d[] parts() => new IParametricCurve2d[] { new Segment2d(V(0, -1), V(4, -1)), new Arc2d(V(4, 0), 1, -90, 90), new Segment2d(V(4, 1), V(0, 1)), new Arc2d(V(0, 0), 1, 90, 270) };
            var slot = new ParametricCurveSequence2(parts(), true);
            slot.Transform(stretch);
            for (int i = 0; i < 4; ++i) {
                CheckFollows("slot", parts()[i], stretch, slot.Curves[i]);
                Assert.True(slot.Curves[i].SampleT(1).Distance(slot.Curves[(i + 1) % 4].SampleT(0)) < 1e-14);
            }
            Assert.IsType<EllipseArc2d>(slot.Curves[1]);

            var circle = CurveUtils2.TransformCurve(new Circle2d(V(1, 1), 2), new TransformSequence2().Scale(V(1, 2)));
            Assert.True(Assert.IsType<Ellipse2d>(circle).Extent.EpsilonEqual(V(2, 4), 1e-14));

            foreach (bool again in new[] { false, true }) {
                var complex = new PlanarComplex() { DistanceAccuracy = 1e-4 };
                complex.Add(new Circle2d(V(1, 2), 3));
                complex.Add(new Arc2d(V(1, 2), 1, 0, 90));
                complex.Transform(stretch, true, again);
                var loop = complex.LoopsItr().Single();
                Assert.InRange(loop.polygon.Area, 2 * Math.PI * 9 - 0.1, 2 * Math.PI * 9);
                Assert.Equal(2 * Math.PI * 9, Assert.IsType<Ellipse2d>(loop.source).Area, 10);
                var open = complex.CurvesItr().Single();
                CheckFollows("open curve", new Arc2d(V(1, 2), 1, 0, 90), stretch, Assert.IsType<EllipseArc2d>(open.source));
                Assert.True(open.polyLine.Start.Distance(stretch.TransformP(V(2, 2))) < 1e-14);
            }
        }

        [Fact]
        public void CopyOfASequence_IsIndependent()
        {
            var sequence = new TransformSequence2().Translation(1, 0);
            var copy = new TransformSequence2(sequence);
            sequence.Translation(0, 5);
            Assert.Equal(V(1, 0), copy.TransformP(Vector2d.Zero));
            copy.Scale(V(2, 2));
            Assert.Equal(V(1, 5), sequence.TransformP(Vector2d.Zero));
        }

        [Fact]
        public void Stretch_IsInvariant()
        {
            foreach (Similarity sim in Similarity.All()) {
                double angle = sim.IsExact ? 0 : 0.7;
                Vector2d move = sim.Translation.xy;
                Matrix2d turn = new Matrix2d(angle);
                Vector2d map(Vector2d p) => (sim.IsExact ? sim.Scale * p : sim.Scale * (turn * p) + move);
                ITransform2 to() => sim.IsExact ? new TransformSequence2().Scale(V(sim.Scale, sim.Scale)) : new TransformSequence2().RotationRad(angle).Scale(V(sim.Scale, sim.Scale)).Translation(move);
                foreach (IParametricCurve2d c in Curves()) {
                    var stretch = new TransformSequence2().RotationDeg(25).Scale(V(3, 0.5), V(1, 2));
                    IParametricCurve2d expected = c.Clone();
                    expected.Transform(new TransformSequence2().Scale(V(1, 1)));       // (normalizes the axes, as the scale of the input below)
                    expected = CurveUtils2.TransformCurve(expected, stretch);
                    // the same stretch in the moved frame
                    var moved = sim.IsExact ? new TransformSequence2().RotationDeg(25).Scale(V(3, 0.5), sim.Scale * V(1, 2))
                        : new TransformSequence2().Translation(-move).RotationRad(-angle).RotationDeg(25).Scale(V(3, 0.5), sim.Scale * V(1, 2)).RotationRad(angle).Translation(move);
                    IParametricCurve2d input = c.Clone();
                    input.Transform(to());
                    IParametricCurve2d actual = CurveUtils2.TransformCurve(input, moved);
                    for (int i = 0; i <= 8; ++i) {
                        double error = map(expected.SampleT(i / 8.0)).Distance(actual.SampleT(i / 8.0));
                        Assert.True(sim.IsExact ? error == 0 : error <= 200 * sim.Scale * sim.Resolution(20), $"{sim} {c.GetType().Name}: {error}");
                    }
                }
            }
        }
    }
}
