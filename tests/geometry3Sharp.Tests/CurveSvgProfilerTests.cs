using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Curve resampling and copies, planar complexes, SVG output and the profiler's times (#3898, package 16) </summary>
    public class CurveSvgProfilerTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);
        static readonly Vector2d[] Square = { V(0, 0), V(10, 0), V(10, 10), V(0, 10) };
        static readonly double[] Ones = { 1, 1, 1, 1 };

        // ---- SVGWriter

        static string Svg(SVGWriter w)
        {
            string path = Path.Combine(Path.GetTempPath(), "g3_" + Guid.NewGuid().ToString("N") + ".svg");
            try {
                IOWriteResult r = w.Write(path);
                Assert.True(r.code == IOCode.Ok, r.message);
                return File.ReadAllText(path);
            } finally { File.Delete(path); }
        }

        static double[] Numbers(string s) => Regex.Matches(s, @"-?[0-9.]+(E-?\d+)?").Cast<Match>().Select(m => double.Parse(m.Value, CultureInfo.InvariantCulture)).ToArray();

        static IParametricCurve2d Curve(string kind)
        {
            switch (kind) {
                case "ellipse": return new Ellipse2d(V(5, 3), V(1, 0), V(0, 1), 20, 10);
                case "ellipse arc": return new EllipseArc2d(V(5, 3), 0, 20, 10, 10, 200);
                case "closed nurbs": return new NURBSCurve2(4, Square, Ones, 3, true, false) { IsClosed = true };
                case "nurbs": return new NURBSCurve2(4, Square, Ones, 2, false, true);
                default: return new BezierCurve2(3, Square);
            }
        }

        [Theory]
        [InlineData("ellipse", "polygon")]
        [InlineData("ellipse arc", "polyline")]
        [InlineData("closed nurbs", "polygon")]
        [InlineData("nurbs", "polyline")]
        [InlineData("bezier", "polyline")]
        public void Svg_AddComplex_DrawsEveryKindOfCurve(string kind, string tag)
        {
            var complex = new PlanarComplex() { DistanceAccuracy = 0.05 };
            PlanarComplex.Element e = complex.Add(Curve(kind));
            var w = new SVGWriter() { FlipY = false };
            w.AddComplex(complex);
            Match m = Regex.Match(Svg(w), "<" + tag + " points=\"([^\"]*)\" style=\"([^\"]*)\"");
            Assert.True(m.Success);
            Assert.Contains(tag == "polygon" ? "grey" : "cyan", m.Groups[2].Value);
            double[] x = Numbers(m.Groups[1].Value);
            var drawn = new List<Vector2d>();
            for (int k = 0; k < x.Length; k += 2) drawn.Add(V(x[k], x[k + 1]));
            List<Segment2d> segments = e.SegmentItr().ToList();
            Assert.Equal(segments.Count, tag == "polygon" ? drawn.Count : drawn.Count - 1);
            for (int k = 0; k < segments.Count; ++k)
                Assert.True(segments[k].P0.Distance(drawn[k]) < 1e-3, kind + " " + k);
        }

        // the turn of an arc command from a in degrees, around the centre that follows from its ends, radius and flags (SVG 1.1, F.6.5); that centre must be the given one
        static double Turn(Vector2d a, double[] arc, Vector2d centre, double radius)
        {
            Vector2d b = V(arc[5], arc[6]), half = 0.5 * (b - a);
            Assert.True(half.Length > 0, "equal ends: nothing is drawn");
            Assert.Equal(radius, arc[0], 3);
            double r = Math.Max(arc[0], half.Length), h = Math.Sqrt(r * r - half.LengthSquared);
            Vector2d c = 0.5 * (a + b) + (arc[3] == arc[4] ? h : -h) * V(half.y, -half.x).Normalized;
            Assert.True(c.Distance(centre) < 0.003, "the file has the centre " + c + " instead of " + centre);
            double angle = Math.Atan2((a - c).x * (b - c).y - (a - c).y * (b - c).x, (a - c).Dot(b - c));
            if (arc[4] == 1 && angle < 0) angle += 2 * Math.PI;         // sweep-flag 1: x turns to y
            if (arc[4] == 0 && angle > 0) angle -= 2 * Math.PI;
            return angle * MathUtil.Rad2Deg;
        }

        [Theory]
        [InlineData(0, 90)]
        [InlineData(0, 360)]
        [InlineData(30, 390)]
        [InlineData(30, 530)]
        [InlineData(10, 200)]
        [InlineData(20, 335)]
        [InlineData(20, 355)]
        [InlineData(0, 359.9999)]
        [InlineData(-90, 45)]
        [InlineData(13, 193)]
        [InlineData(13, 164)]
        [InlineData(13, 162)]
        [InlineData(13, 253.5)]
        public void Svg_Arc_TurnsTheRightWayAndAllTheWay(double start, double end)
        {
            foreach (double radius in new[] { 10, 1, 0.1 })
            foreach (bool flip in new[] { false, true })
                foreach (bool reversed in new[] { false, true })
                    foreach (bool complex in new[] { false, true }) {
                        var arc = new Arc2d(V(3.0004, 4.0003), radius, start, end) { IsReversed = reversed };
                        var w = new SVGWriter() { FlipY = flip };
                        if (complex) { var c = new PlanarComplex(); c.Add(arc); w.AddComplex(c); } else w.AddArc(arc);
                        string svg = Svg(w);
                        AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
                        if (complex) { var c = new PlanarComplex(); c.Add(arc); box = c.Bounds(); } else box = arc.Bounds;
                        Func<Vector2d, Vector2d> map = p => flip ? V(p.x, box.Min.y + box.Max.y - p.y) : p;
                        string d = Regex.Match(svg, " d=\"([^\"]*)\"").Groups[1].Value;
                        string[] parts = d.Split('A');
                        double[] m = Numbers(parts[0]);
                        Vector2d at = V(m[0], m[1]);
                        Assert.True(at.Distance(map(arc.P0)) < 0.001);
                        double turn = 0;
                        foreach (string part in parts.Skip(1)) {
                            double[] a = Numbers(part);
                            turn += Turn(at, a, map(arc.Center), radius);
                            at = V(a[5], a[6]);
                        }
                        Assert.True(at.Distance(map(end - start > 360 ? arc.P0 : arc.P1)) < 0.001);
                        double expected = (flip == reversed ? 1 : -1) * Math.Min(end - start, 360);       // (more than one turn is a circle)
                        Assert.True(Math.Abs(turn - expected) < 0.5 / radius, d + ": " + turn + " instead of " + expected);
                    }
        }

        [Fact]
        public void Svg_TheSameObjectWithTwoStyles_IsDrawnInBoth()
        {
            var w = new SVGWriter();
            var circle = new Circle2d(V(0, 0), 5);
            var graph = new DGraph2();
            graph.AppendEdge(graph.AppendVertex(V(0, 0)), graph.AppendVertex(V(1, 0)));
            var polygon = new Polygon2d(Square); var line = new PolyLine2d(Square); var arc = new Arc2d(V(0, 0), 5, 0, 90);
            foreach (string colour in new[] { "red", "blue" }) {
                SVGWriter.Style s = SVGWriter.Style.Outline(colour, 2);
                w.AddCircle(circle, s); w.AddGraph(graph, s); w.AddPolygon(polygon, s); w.AddPolyline(line, s); w.AddArc(arc, s); w.AddLine(new Segment2d(V(0, 0), V(1, 1)), s);
            }
            w.AddCircle(circle); w.AddGraph(graph); w.AddPolygon(polygon); w.AddPolyline(line); w.AddArc(arc); w.AddLine(new Segment2d(V(0, 0), V(1, 1)));
            w.DefaultCircleStyle = w.DefaultDGraphStyle = w.DefaultPolygonStyle = w.DefaultPolylineStyle = w.DefaultArcStyle = w.DefaultLineStyle = SVGWriter.Style.Outline("pink", 1);
            string svg = Svg(w);
            foreach (string colour in new[] { "red", "blue", "pink" })
                Assert.Equal(6, Regex.Matches(svg, "stroke:" + colour).Count);
        }

        [Fact]
        public void Svg_QuickWrite_ReportsAFileThatCannotBeWritten()
        {
            string path = Path.Combine(Path.GetTempPath(), "g3_no_such_folder_" + Guid.NewGuid().ToString("N"), "x.svg");
            var solid = new List<GeneralPolygon2d> { new GeneralPolygon2d(new Polygon2d(Square)) };
            Assert.Throws<IOException>(() => SVGWriter.QuickWrite(solid, path));
            Assert.Throws<IOException>(() => SVGWriter.QuickWrite(solid, "red", 1, solid, "blue", 1, path));
            Assert.Throws<IOException>(() => SVGWriter.QuickWrite(new DGraph2(), path));
        }

        // ---- CurveResampler, DCurve3

        static DCurve3 OnX(bool closed, params double[] x) => new DCurve3(x.Select(a => new Vector3d(a, 0, 0)), closed);

        [Theory]
        [InlineData(new double[] { 0, 10, 10.1, 20 }, new double[] { 0, 10, 20 })]
        [InlineData(new double[] { 0, 0.1, 10, 20 }, new double[] { 0, 10, 20 })]
        [InlineData(new double[] { 0, 10, 19.9, 20 }, new double[] { 0, 10, 20 })]
        [InlineData(new double[] { 0, 10, 10.1, 10.2, 10.3, 10.4, 20 }, new double[] { 0, 10, 20 })]
        [InlineData(new double[] { 0, 10, 10.6, 11.2, 11.8, 20 }, new double[] { 0, 10, 11.2, 20 })]
        [InlineData(new double[] { 0, 0.4, 0.8 }, new double[] { 0, 0.8 })]
        [InlineData(new double[] { 0, 0.5, 10, 11, 20 }, new double[] { 0, 10, 11, 20 })]     // (an edge of exactly the minimum is not short)
        public void SplitCollapse_LeavesNoShortEdge(double[] x, double[] expected)
        {
            Assert.Equal(expected, new CurveResampler().SplitCollapseResample(OnX(false, x), 100, 1).Select(p => p.x));
        }

        [Fact]
        public void SplitCollapse_RandomCurves_KeepBothLimits()
        {
            var rng = new Random(4);
            var resampler = new CurveResampler();
            for (int run = 0; run < 3000; ++run) {
                bool closed = run % 2 == 0;
                int n = rng.Next(2, 25);
                var v = new List<Vector3d> { Vector3d.Zero };
                while (v.Count < n) {
                    double step = rng.Next(3) == 0 ? 8 * rng.NextDouble() : 1.2 * rng.NextDouble();
                    v.Add(v[v.Count - 1] + step * new Vector3d(rng.NextDouble() - 0.3, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized);
                }
                var curve = new DCurve3(v, closed);
                List<Vector3d> r = resampler.SplitCollapseResample(curve, 3, 1);
                if (r == null) continue;
                string at = "run " + run;
                Assert.Equal(v[0], r[0]);
                if (!closed) Assert.Equal(v[n - 1], r[r.Count - 1]);
                int edges = closed ? r.Count : r.Count - 1;
                bool tiny = closed ? v.Any(q => v.All(p => Math.Min(p.Distance(v[0]), p.Distance(q)) < 2)) : r.Count == 2 || r.Count == 3 && r[0] == r[2];     // (closed: around two places)
                Assert.True(edges >= (closed && n >= 3 ? 3 : 1), at);
                for (int k = 0; k < edges; ++k) {
                    double length = r[k].Distance(r[(k + 1) % r.Count]);
                    Assert.True(length <= 3 + 1e-9, at + ", edge " + k + " of " + edges + " is " + length + " long");
                    Assert.True(length >= 1 - 1e-9 || tiny, at + ", edge " + k + " of " + edges + " is " + length + " long");
                }
                // every vertex of the input is near the result
                foreach (Vector3d p in v) {
                    double d = double.MaxValue;
                    for (int k = 0; k < edges; ++k) d = Math.Min(d, new Segment3d(r[k], r[(k + 1) % r.Count]).DistanceSquared(p));
                    Assert.True(Math.Sqrt(d) < 2, at + ": a vertex is " + Math.Sqrt(d) + " away");
                }
            }
        }

        [Fact]
        public void SplitCollapse_ShortCurves_KeepTheirEndsAndTheirArea()
        {
            Vector3d P(double x, double y) { return new Vector3d(x, y, 0); }
            var resampler = new CurveResampler();
            // an open curve that ends where it starts
            Vector3d[] open = { P(0, 0), P(0.6, 0), P(0.6, 0.6), P(0, 0.6), P(0, 0) };
            Assert.Equal(new[] { open[0], open[2], open[0] }, resampler.SplitCollapseResample(new DCurve3(open, false), 100, 1));
            // a closed one that repeats its first vertex
            Vector3d[] loop = { P(0, 0), P(10, 0), P(10, 10), P(0, 0) };
            Assert.Equal(loop.Take(3), resampler.SplitCollapseResample(new DCurve3(loop, true), 100, 1));
            // a narrow loop is not folded into a line, and its edges are split
            List<Vector3d> r = resampler.SplitCollapseResample(new DCurve3(new[] { P(0, 0), P(10, 0), P(10, 0.5) }, true), 3, 1);
            Assert.Equal(new[] { P(0, 0), P(10, 0), P(10, 0.5) }, r.Where((p, k) => k == 0 || k == 4 || k == 5));
            Assert.Equal(9, r.Count);
        }

        [Fact]
        public void Resample_CurveWithoutAnEdge_NeedsNoChange()
        {
            foreach (bool closed in new[] { false, true })
                foreach (DCurve3 c in new[] { OnX(closed), OnX(closed, 1) }) {
                    Assert.Null(new CurveResampler().SplitResample(c, 1));
                    Assert.Null(new CurveResampler().SplitCollapseResample(c, 1, 0.1));
                }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SplitCollapse_IsSimilarityInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            var v = new[] { new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10.03, 0.05, 0), new Vector3d(10, 12, 1), new Vector3d(0.02, 0.05, 0.01) };
            foreach (bool closed in new[] { false, true }) {
                List<Vector3d> expected = new CurveResampler().SplitCollapseResample(new DCurve3(v, closed), 4, 0.1);
                List<Vector3d> actual = new CurveResampler().SplitCollapseResample(new DCurve3(Array.ConvertAll(v, s.Apply), closed), s.ApplyLength(4), s.ApplyLength(0.1));
                Assert.Equal(expected.Count, actual.Count);
                for (int k = 0; k < actual.Count; ++k)
                    if (s.IsExact) Assert.Equal(s.Apply(expected[k]), actual[k]);
                    else Assert.True(actual[k].Distance(s.Apply(expected[k])) <= 1e-9 * (1 + s.Apply(expected[k]).Length));
            }
        }

        [Fact]
        public void ResampleSharpTurns_TheStartOfALoopIsSkippedLikeTheOthers()
        {
            Vector3d[] v = { new Vector3d(5, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10, 10, 0), new Vector3d(0, 10, 0), new Vector3d(0, 0, 0) };
            List<Vector3d> r = new DCurve3(v, true).ResampleSharpTurns(90.5, 179).Vertices.ToList();
            Assert.Equal(12, r.Count);
            Assert.DoesNotContain(v[0], r);
            // the ends of an open curve stay, also where it would be flat
            r = new DCurve3(v, false).ResampleSharpTurns(90.5, 0).Vertices.ToList();
            Assert.Equal(new[] { v[0], v[4] }, r);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(30)]
        [InlineData(60)]
        public void ResampleSharpTurns_ALoopWithOneCorner_KeepsItsSize(int start)
        {
            // a drop: an arc of the unit circle and a tip
            List<Vector3d> v = Enumerable.Range(0, 61).Select(k => (60 + 4 * k) * MathUtil.Deg2Rad).Select(a => new Vector3d(Math.Cos(a), Math.Sin(a), 0)).ToList();
            var tip = new Vector3d(2, 0, 0);
            v.Add(tip);
            v = v.Skip(start).Concat(v.Take(start)).ToList();
            DCurve3 r = new DCurve3(v, true).ResampleSharpTurns(90, 170);
            Assert.Contains(tip, r.Vertices);
            AxisAlignedBox3d box = r.GetBoundingBox();
            Assert.True(box.Width > 2 && box.Height > 0.8 && r.VertexCount < 8, box + " " + r.VertexCount);
        }

        [Fact]
        public void ResampleSharpTurns_LoopsWithTwoCornersOrNone_KeepTheirSize()
        {
            // half a disc that starts at the top
            List<Vector3d> v = Enumerable.Range(0, 61).Select(k => (90 + 3 * k) % 360).Where(a => a <= 180).Select(a => new Vector3d(Math.Cos(a * MathUtil.Deg2Rad), Math.Sin(a * MathUtil.Deg2Rad), 0)).ToList();
            v.AddRange(Enumerable.Range(0, 30).Select(k => new Vector3d(Math.Cos(3 * k * MathUtil.Deg2Rad), Math.Sin(3 * k * MathUtil.Deg2Rad), 0)));
            DCurve3 r = new DCurve3(v, true).ResampleSharpTurns(95, 170);
            Assert.True(r.GetBoundingBox().Height > 0.99 && r.GetBoundingBox().Width > 1.99, r.GetBoundingBox().ToString());
            // a thin lens keeps a third vertex beside its two ends, a thin drop two
            v = Enumerable.Range(0, 80).Select(k => 9 * k * MathUtil.Deg2Rad / 2).Select(a => new Vector3d(Math.Cos(a), 0.05 * Math.Sin(a) * Math.Abs(Math.Sin(a)), 0)).ToList();
            Assert.Equal(3, new DCurve3(v, true).ResampleSharpTurns(5, 170).VertexCount);
            v = Enumerable.Range(0, 1600).Select(k => k * Math.PI / 800).Select(a => new Vector3d(Math.Cos(a), 0.05 * Math.Sin(a) * Math.Sin(a / 2), 0)).ToList();
            Assert.Equal(3, new DCurve3(v, true).ResampleSharpTurns(5, 170).VertexCount);
            // the vertices kept of a loop without a corner are no corners either
            v = Enumerable.Range(0, 90).Select(k => new Vector3d(Math.Cos(4 * k * MathUtil.Deg2Rad), Math.Sin(4 * k * MathUtil.Deg2Rad), 0)).ToList();
            Assert.Equal(3, new DCurve3(v, true).ResampleSharpTurns(180, 170).VertexCount);
        }

        [Fact]
        public void ResampleSharpTurns_CornersCloseTogether_KeepTheLoop()
        {
            // most of a circle and a blunt tip with four corners, started opposite the tip
            List<Vector3d> v = Enumerable.Range(0, 121).Select(k => (20 + 320 * k / 120.0) * MathUtil.Deg2Rad).Select(a => new Vector3d(Math.Cos(a), Math.Sin(a), 0)).ToList();
            v.AddRange(new[] { new Vector3d(1.2, -0.3, 0), new Vector3d(1.2, 0.3, 0) });
            v = v.Skip(60).Concat(v.Take(60)).ToList();
            AxisAlignedBox3d box = new DCurve3(v, true).ResampleSharpTurns(90, 170).GetBoundingBox();
            Assert.True(box.Width > 2.1 && box.Height > 1, box.ToString());
            // corners that span the loop: a rectangle keeps nothing else, also if it starts within a side
            v = new List<Vector3d>() { new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 1, 0), new Vector3d(1, 1.02, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 0) };
            Assert.Equal(4, new DCurve3(v, true).ResampleSharpTurns(89, 170).VertexCount);
        }

        [Fact]
        public void SplitCollapseResample_NoMinimumAndRepeatedPlaces()
        {
            var open = new DCurve3(new[] { 0, 10, 10.1, 20 }.Select(x => new Vector3d(x, 0, 0)), false);
            foreach (double min in new[] { -1.0, 0, double.NaN })
                Assert.Equal(new[] { 0, 5, 10, 10.1, 15.05, 20 }, new CurveResampler().SplitCollapseResample(open, 6, min).Select(p => Math.Round(p.x, 9)));
            Vector3d a = Vector3d.Zero, b = new Vector3d(2.9, 0, 0);
            foreach (Vector3d[] loop in new[] { new[] { a, a, b }, new[] { a, b, b }, new[] { a, b, a } }) {
                List<Vector3d> r = new CurveResampler().SplitCollapseResample(new DCurve3(loop, true), 1, 1);
                Assert.Equal(6, r.Count);
                for (int k = 0; k < 6; ++k) Assert.Equal(2.9 / 3, r[k].Distance(r[(k + 1) % 6]), 9);
                // nothing between them to split: three vertices stay
                Assert.Equal(3, new CurveResampler().SplitCollapseResample(new DCurve3(loop, true), 10, 1).Count);
            }
        }

        // ---- NURBSCurve2, BezierCurve2

        [Fact]
        public void Clone_KeepsTheTimeInterval()
        {
            var nurbs = new NURBSCurve2(4, Square, Ones, 2, false, true);
            var bezier = new BezierCurve2(3, Square);
            foreach (BaseCurve2 c in new BaseCurve2[] { nurbs, bezier }) {
                c.SetTimeInterval(0.25, 0.75);
                var copy = (BaseCurve2)((IParametricCurve2d)c).Clone();
                Assert.Equal(0.25, copy.GetMinTime());
                Assert.Equal(0.75, copy.GetMaxTime());
                Assert.Equal(c.GetTotalLength(), copy.GetTotalLength());
            }
        }

        [Fact]
        public void ContinuousParamIntervals_EndAtTheCornersOfAPolyline()
        {
            Assert.Equal(new[] { 0, 1 / 3.0, 2 / 3.0, 1 }, new NURBSCurve2(4, Square, Ones, 1, false, true).GetContinuousParamIntervals().Select(t => Math.Round(t, 15)).Zip(new[] { 0, 1 / 3.0, 2 / 3.0, 1 }, (a, b) => Math.Abs(a - b) < 1e-14 ? b : a));
            Assert.Equal(new double[] { 0, 1 }, new NURBSCurve2(4, Square, Ones, 2, false, true).GetContinuousParamIntervals());
            var five = Square.Concat(new[] { V(-5, 5) }).ToArray();
            Assert.Equal(new[] { 0, 0.5, 1 }, new NURBSCurve2(5, five, new double[] { 1, 1, 1, 1, 1 }, 2, false, new[] { 0.5, 0.5 }).GetContinuousParamIntervals());
        }

        // ---- PlanarComplex

        [Fact]
        public void PlanarComplex_AnEmptyPolyline_IsLeftOut()
        {
            var c = new PlanarComplex();
            c.Add(new PolyLine2d());
            c.Add(new PolyLine2d(Square));
            Assert.Single(c.FindOpenCurves().Polylines);
            Assert.Single(c.FindOpenCurves(0).Polylines);
            Assert.Equal(new[] { Square[0], Square[3] }, c.EndpointsItr().Select(e => e.v));
        }

        [Fact]
        public void PlanarComplex_SplittingAndJoining_KeepsTheColour()
        {
            var c = new PlanarComplex();
            c.Add(CurveUtils2.Convert(new Polygon2d(Square))).Color = Colorf.Red;
            c.Add(CurveUtils2.Convert(new Polygon2d(Square)));
            c.SplitAllLoops();
            Assert.Equal(8, c.ElementCount);
            Assert.Equal(4, c.ElementsItr().Count(e => e.HasSetColor && e.Color == Colorf.Red));
            Assert.Equal(4, c.ElementsItr().Count(e => !e.HasSetColor && e.Color == Colorf.Black));
            Assert.Equal(4, c.Clone().ElementsItr().Count(e => e.HasSetColor && e.Color == Colorf.Red));

            foreach (bool convert in new[] { false, true }) {
                c = new PlanarComplex();
                c.Add(new Segment2d(V(0, 0), V(1, 0))).Color = Colorf.Red;
                c.Add(new Segment2d(V(1, 0), V(0, 1)));
                c.Add(new Segment2d(V(0, 1), V(0, 0)));
                for (int k = 0; k < 2; ++k) {
                    ComplexEndpoint2d a = c.EndpointsItr().First(e => e.element.HasSetColor && !e.isStart), b = c.EndpointsItr().First(e => !e.element.HasSetColor && e.isStart && e.v.Distance(a.v) < 1e-9);
                    c.JoinElements(a, b, convert ? 0 : MathUtil.ZeroTolerance);
                }
                if (convert) c.ConvertToLoop(c.CurvesItr().Single(), 1e-6);
                PlanarComplex.SmoothLoopElement loop = c.LoopsItr().Single();
                Assert.True(loop.HasSetColor && loop.Color == Colorf.Red);
            }
            // either of the two may have the colour, however they are joined
            foreach (bool first in new[] { false, true })
                foreach (bool startA in new[] { false, true })
                    foreach (bool startB in new[] { false, true }) {
                        c = new PlanarComplex();
                        PlanarComplex.Element a = c.Add(new Segment2d(V(startA ? 1 : 0, 0), V(startA ? 0 : 1, 0))), b = c.Add(new Segment2d(V(startB ? 1 : 2, 0), V(startB ? 2 : 1, 0)));
                        (first ? a : b).Color = Colorf.Red;
                        c.JoinElements(c.EndpointsItr().Single(e => e.element == a && e.isStart == startA), c.EndpointsItr().Single(e => e.element == b && e.isStart == startB));
                        Assert.Equal(Colorf.Red, Assert.Single(c.ElementsItr()).Color);
                    }
        }

        // ---- Arrangement2d

        static Arrangement2d Dashes(double distance, params Vector2d[] ends)
        {
            var a = new Arrangement2d(new AxisAlignedBox2d(-10, -10, 10, 10));
            for (int k = 0; k < ends.Length; k += 2) a.Insert(ends[k], ends[k + 1]);
            a.ConnectOpenBoundaries(distance);
            return a;
        }

        static int Ends(DGraph2 g) => g.VertexIndices().Count(v => g.IsBoundaryVertex(v));

        static bool Joined(DGraph2 g, Vector2d a, Vector2d b)
        {
            return g.FindEdge(g.VertexIndices().Single(v => g.GetVertex(v).Distance(a) < 1e-9), g.VertexIndices().Single(v => g.GetVertex(v).Distance(b) < 1e-9)) >= 0;
        }

        [Fact]
        public void ConnectOpenBoundaries_JoinsDashesShorterThanTheGap()
        {
            DGraph2 g = Dashes(0.5, V(0, 0), V(0.3, 0), V(0.7, 0), V(1, 0), V(1.4, 0), V(1.7, 0)).Graph;
            Assert.Equal(5, g.EdgeCount);
            Assert.Equal(2, Ends(g));
            // across a bend the ends that face each other are joined, whichever was inserted first
            foreach (bool turn in new[] { false, true }) {
                Vector2d p = V(0, 0), q = V(0.1, 0), r = V(0.4, 0.05), s = V(0.6, 0.15);
                g = (turn ? Dashes(0.5, q, p, s, r) : Dashes(0.5, p, q, r, s)).Graph;
                Assert.Equal(3, g.EdgeCount);
                Assert.True(Joined(g, q, r));
            }
            // an end whose partner is nearer to the first candidate still finds the one on its own side
            g = Dashes(0.5, V(0, 0), V(0.3, 0), V(-0.45, 0), V(-0.75, 0), V(-1.1, 0), V(-0.8, 0), V(0.35, 0), V(0.65, 0)).Graph;
            Assert.Equal(7, g.EdgeCount);
            Assert.Equal(2, Ends(g));
            // an end does not go back over its own segment when the other end is joined already
            g = Dashes(0.6, V(0.1, 0), V(0, 0.02), V(0.9, 0), V(1.9, 0), V(0.5, 0), V(0.4, 0)).Graph;
            Assert.Equal(5, g.EdgeCount);
            Assert.True(Joined(g, V(0.1, 0), V(0.4, 0)) && Joined(g, V(0.5, 0), V(0.9, 0)));
            // the end of a line of several segments takes the nearest one
            var line = new Arrangement2d(new AxisAlignedBox2d(-10, -10, 10, 10));
            line.Insert(new PolyLine2d(new[] { V(0, 0), V(0.3, 0), V(0.3, -3) }));
            line.Insert(V(0.25, 0.3), V(0.25, 3));
            line.Insert(V(-0.45, 0), V(-3, 0));
            line.ConnectOpenBoundaries(0.5);
            Assert.True(Joined(line.Graph, V(0, 0), V(0.25, 0.3)));
            // two overlapping segments whose outer ends are joined: the ends that are left face away from each other and are joined all the same
            g = Dashes(0.7, V(-0.45, 0.1), V(-2, 0.1), V(1.05, 0), V(3, 0), V(0, 0), V(1, 0), V(0.6, 0.1), V(-0.4, 0.1)).Graph;
            Assert.Equal(7, g.EdgeCount);
            Assert.Equal(2, Ends(g));
            // nothing to join: a segment alone, or a gap wider than the distance
            Assert.Equal(1, Dashes(0.5, V(0, 0), V(0.3, 0)).Graph.EdgeCount);
            Assert.Equal(2, Dashes(0.5, V(0, 0), V(0.3, 0), V(0.9, 0), V(1.2, 0)).Graph.EdgeCount);
        }

        // ---- LocalProfiler

        [Theory]
        [InlineData(0, 0, 0, 5, "05.0000000")]
        [InlineData(0, 0, 1, 15, "01:15.0000000")]
        [InlineData(0, 1, 0, 5, "01:00:05.0000000")]
        [InlineData(1, 1, 2, 3, "1.01:02:03.0000000")]
        [InlineData(12, 0, 0, 0, "12.00:00:00.0000000")]
        public void Profiler_LongTimes_KeepTheirMinutesHoursAndDays(int days, int hours, int minutes, int seconds, string expected)
        {
            var span = new TimeSpan(days, hours, minutes, seconds);
            Assert.Equal(expected, string.Format(CultureInfo.InvariantCulture, BlockTimer.TimeFormatString(span), span));
            var p = new LocalProfiler();
            p.Start("a").Stop();
            p.Get("a").Accumulated = span;
            Assert.Contains("a: " + expected + " ", p.AllAccumulatedTimes());
            Assert.Contains("a: " + expected + " ", p.AllAccumulatedTicks());
            // the elapsed time has its own format, whatever was accumulated before
            Assert.Matches(@"^00\.\d{7}$", p.Elapsed("a"));
        }
    }
}
