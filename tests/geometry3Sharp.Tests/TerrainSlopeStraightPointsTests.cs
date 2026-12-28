using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign with extra points on a straight stretch of a toe: in turned or moved coordinates they lie beside the line by
    /// the rounding, and the slopes of the segments are almost one plane. The same slope as without the points.
    /// </summary>
    public class TerrainSlopeStraightPointsTests
    {
        static readonly double[] Several = { 0.25, 0.5, 0.8 }, NearEnds = { 0.001, 0.3, 0.31, 0.995 };

        static Vector3d[] Corners(string toe)
        {
            switch (toe) {
                case "level": return new[] { new Vector3d(-4, 0, 0), new Vector3d(0, 0, 0) };
                case "climbing": return new[] { new Vector3d(-4, 0, 0), new Vector3d(0, 0, 0.45) };
                case "closed": return new[] { new Vector3d(-4, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, 3, 0), new Vector3d(-4, 3, 0) };
                case "bent": return new[] { new Vector3d(-4, -2, 0), new Vector3d(-1, 0, 0.1), new Vector3d(3, 0.5, -0.2) };
            }
            throw new ArgumentException(toe);
        }

        static Func<Vector3d, Vector3d> Turned(double degrees, double origin)
        {
            double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
            return v => new Vector3d(0.7 * origin + c * v.x - s * v.y, origin + s * v.x + c * v.y, v.z);
        }

        // wavy ground around z = ground (mirrored for a fill)
        static TerrainSlopeDesign Ground(Func<Vector3d, Vector3d> place, TerrainSlopeDesign.Directions direction, bool local, double length = 1)
        {
            bool fill = direction == TerrainSlopeDesign.Directions.Fill;
            double ground = direction == TerrainSlopeDesign.Directions.Auto ? 0.15 : 1;
            const int nx = 29, ny = 25;
            var m = new DMesh3();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = i - 14 + 0.37, y = j - 10 + 0.21, z = ground + 0.3 * Math.Sin(0.9 * x) * Math.Cos(0.7 * y);
                    m.AppendVertex(place(new Vector3d(x, y, fill ? -z : z)));
                }
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    int a = j * nx + i, d = a + nx;
                    m.AppendTriangle(a, a + 1, d + 1); m.AppendTriangle(a, d + 1, d);
                }
            return new TerrainSlopeDesign { Terrain = m, Tolerance = 0.02 * length, BuildComposite = true, LocalFrame = local, Direction = direction };
        }

        // the toe with points at the given shares of each side, starting with the point 'start'
        static TerrainSlopeDesign Design(string toe, double[] shares, Func<Vector3d, Vector3d> place,
                                         TerrainSlopeDesign.Directions direction = TerrainSlopeDesign.Directions.Cut, bool local = false, double length = 1, int start = 0)
        {
            var d = Ground(place, direction, local, length);
            Vector3d[] c = Corners(toe);
            bool closed = toe == "closed", fill = direction == TerrainSlopeDesign.Directions.Fill;
            Func<Vector3d, Vector3d> at = p => place(new Vector3d(p.x, p.y, fill ? -p.z : p.z));
            var points = new List<Vector3d>();
            for (int i = 0; i < (closed ? c.Length : c.Length - 1); ++i) {
                Vector3d a = c[i], b = c[(i + 1) % c.Length];
                points.Add(at(a));
                foreach (double f in shares) points.Add(at(a + f * (b - a)));
            }
            if (closed == false) points.Add(at(c[c.Length - 1]));
            points = points.Skip(start).Concat(points.Take(start)).ToList();
            d.Toes.Add(SlopeToe.Constant(points, closed, closed ? SlopeToe.Sides.Outside : SlopeToe.Sides.Left, SlopeSpec.Ratio(1.3)));
            return d;
        }

        static double Built(TerrainSlopeDesign d, string what)
        {
            Assert.True(d.Compute(), $"{what}: {d.Status} {d.Message}");
            if (d.Direction != TerrainSlopeDesign.Directions.Auto) TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            Assert.True(d.Composite.CheckValidity(true, FailMode.ReturnOnly), what);     // (it may touch itself in a point at a toe)
            return d.Volume;
        }

        [Theory]
        [InlineData("level", 0, 1e-6)]
        [InlineData("level", 300, 1e-6)]
        [InlineData("level", 5712000, 1e-6)]
        [InlineData("climbing", 0, 1e-6)]
        [InlineData("climbing", 300, 1e-6)]
        [InlineData("climbing", 5712000, 1e-6)]
        [InlineData("closed", 0, 1e-4)]       // (the facets of the corners take the plane of a side next to them or not)
        [InlineData("closed", 300, 1e-4)]
        [InlineData("closed", 5712000, 1e-4)]
        [InlineData("bent", 0, 1e-4)]
        [InlineData("bent", 300, 1e-4)]
        [InlineData("bent", 5712000, 1e-4)]
        public void ExtraPoints_TheSameSlope(string toe, double origin, double share)
        {
            foreach (double degrees in new[] { 4.65, 34.65, 79.65, 154.65, 289.65 })
                foreach (bool local in new[] { false, true }) {
                    var direction = degrees > 100 ? TerrainSlopeDesign.Directions.Fill : TerrainSlopeDesign.Directions.Cut;
                    string what = $"{toe}, {degrees} degrees at {origin}, local {local}";
                    double expected = Built(Design(toe, new double[0], Turned(degrees, origin), direction, local), what);
                    foreach (double[] shares in new[] { Several, NearEnds })
                        Assert.Equal(expected, Built(Design(toe, shares, Turned(degrees, origin), direction, local), $"{what}, {shares.Length} points"), share * expected);
                }
        }

        [Fact]
        public void ExtraPoints_CutAndFill()
        {
            foreach (string toe in new[] { "climbing", "closed" })
                foreach (double degrees in new[] { 4.65, 109.3, 124.65, 289.3 })
                    foreach (bool local in new[] { false, true }) {
                        var auto = TerrainSlopeDesign.Directions.Auto;
                        string what = $"{toe}, {degrees} degrees, local {local}";
                        double expected = Built(Design(toe, new double[0], Turned(degrees, 300), auto, local), what);
                        foreach (double[] shares in new[] { Several, NearEnds, new[] { 0.998 } })
                            Assert.Equal(expected, Built(Design(toe, shares, Turned(degrees, 300), auto, local), what), 1e-4 * Math.Max(1, Math.Abs(expected)));
                    }
        }

        // points a millimetre from the corners at UTM coordinates: only the plane next to the slope side's strip separates the segments there
        [Fact]
        public void ExtraPoints_CutAndFillAtUtm()
        {
            foreach (double degrees in new[] { 124.65, 214.65 }) {
                var place = Turned(degrees, 5.7e6);
                double expected = Built(Design("closed", new double[0], place, TerrainSlopeDesign.Directions.Auto), degrees + " degrees");
                Assert.Equal(expected, Built(Design("closed", NearEnds, place, TerrainSlopeDesign.Directions.Auto), degrees + " degrees, with points"), 1e-4 * Math.Max(1, expected));
            }
        }

        // (the planes at a point off the line by an ulp are lowered by more than the rounding of a height)
        [Fact]
        public void PointsNearTheCorners_CutAndFill()
        {
            var auto = TerrainSlopeDesign.Directions.Auto;
            double expected = Built(Design("closed", new double[0], Turned(244.65, 0), auto), "without the points");
            Assert.Equal(expected, Built(Design("closed", new[] { 0.998 }, Turned(244.65, 0), auto), "with the points"), 1e-4 * Math.Max(1, expected));
        }

        // (the toe lowering starts below the lowered planes)
        [Fact]
        public void OnePoint_CutAndFillAtUtmWithLocalFrame()
        {
            var place = Turned(94.65, 5.7e6);
            var auto = TerrainSlopeDesign.Directions.Auto;
            double expected = Built(Design("level", new double[0], place, auto, true), "without the point");
            Assert.Equal(expected, Built(Design("level", new[] { 0.5 }, place, auto, true), "with the point"), 1e-6 * Math.Max(1, expected));
        }

        // points exactly on the line lower nothing
        [Fact]
        public void PointsExactlyOnTheLine_LowerNothing()
        {
            var plain = Design("level", new double[0], p => p); var d = Design("level", Several, p => p);
            Assert.Equal(Built(plain, "without points"), Built(d, "with points"), 1e-12);
            Assert.Equal(plain.UsedToeLowering, d.UsedToeLowering);
            Assert.Equal(3, d.StraightPointCount);
        }

        // a closed toe may start anywhere on a side
        [Fact]
        public void ClosedToe_TheFirstPointDoesNotMatter()
        {
            double expected = Built(Design("closed", Several, Turned(34.65, 300), local: true), "from a corner");
            for (int start = 1; start < 8; ++start) {
                var d = Design("closed", Several, Turned(34.65, 300), local: true, start: start);
                Assert.Equal(expected, Built(d, "from point " + start), 1e-9 * expected);
                Assert.Equal(12, d.StraightPointCount);
            }
        }

        // each segment keeps its own part of the slope: beside its middle, the slope is its
        [Fact]
        public void EachSegmentKeepsItsPart()
        {
            foreach (double degrees in new[] { 0, 34.65, 154.65 }) {
                var place = Turned(degrees, 300);
                var d = Design("level", Several, place, local: true);
                Built(d, degrees.ToString());
                Assert.Equal(3, d.StraightPointCount);
                double[] x = { -4, -3, -2, -0.8, 0 };
                for (int k = 0; k < 4; ++k)
                    foreach (double y in new[] { 1e-3, 0.3 }) {
                        Vector2d p = place(new Vector3d(0.5 * (x[k] + x[k + 1]), y, 0)).xy - d.UsedOrigin;
                        int t = d.SlopeSurface.TriangleIndices().Single(i => {
                            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                            d.SlopeSurface.GetTriVertices(i, ref a, ref b, ref c);
                            return ExactPredicates.Orient2d(a.xy, b.xy, p) > 0 && ExactPredicates.Orient2d(b.xy, c.xy, p) > 0 && ExactPredicates.Orient2d(c.xy, a.xy, p) > 0;
                        });
                        Assert.Equal(k, d.SlopeSurface.GetTriangleGroup(t));
                    }
            }
        }

        // a bend of a millimetre is one, and so is a change of the slope
        [Fact]
        public void BendsAreKept()
        {
            var place = Turned(34.65, 300);
            foreach (Vector3d middle in new[] { new Vector3d(-2, 1e-3, 0), new Vector3d(-2, 0, 1e-3), new Vector3d(-2, 1e-11, 0) }) {
                var d = Ground(place, TerrainSlopeDesign.Directions.Cut, false);
                d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { place(new Vector3d(-4, 0, 0)), place(middle), place(Vector3d.Zero) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1.3)));
                Built(d, middle.ToString());
                Assert.Equal(0, d.StraightPointCount);
            }
            Func<double, double, double> volume = (first, second) => {
                var d = Design("level", new[] { 0.5 }, place);
                d.Toes[0].CutStart = d.Toes[0].CutEnd = new[] { SlopeSpec.Ratio(first), SlopeSpec.Ratio(second) };
                double v = Built(d, first + " and " + second);
                Assert.Equal(first == second ? 1 : 0, d.StraightPointCount);
                return v;
            };
            double flat = volume(1, 1), steep = volume(1.3, 1.3), mixed = volume(1, 1.3);
            Assert.True(Math.Abs(flat - steep) > 0.1 * flat && Math.Abs(mixed - 0.5 * (flat + steep)) < 0.4 * Math.Abs(flat - steep), $"{flat} {mixed} {steep}");
        }

        // two toes with a last segment of millimetres on their end lines: these run across the whole stretch, not across the short
        // segment, whose direction is off by the rounding; and no triangle is turned over at the other toe's end
        [Theory]
        [InlineData(0, 1.25)]
        [InlineData(300, 0.5)]
        [InlineData(1000, 0.5)]
        [InlineData(30000, 0.5)]
        [InlineData(5712000, 0.5)]
        [InlineData(5712000, 1.25)]
        public void ShortLastSegments_FacingToes(double origin, double apart)
        {
            Func<double, double, double> volume = (degrees, last) => {
                var place = Turned(degrees, origin);
                var d = Ground(place, TerrainSlopeDesign.Directions.Cut, origin > 0);
                foreach (bool first in new[] { true, false }) {
                    double y = first ? 0 : apart;
                    var l = new List<Vector3d> { new Vector3d(first ? -4 : 4, y, 0), new Vector3d(first ? -last : last, y, 0), new Vector3d(0, y, 0) };
                    if (last == 0) l.RemoveAt(1);
                    if (first == false) l.Reverse();
                    d.Toes.Add(SlopeToe.Constant(l.Select(place).ToList(), false, first ? SlopeToe.Sides.Left : SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
                }
                return Built(d, $"{degrees} degrees at {origin}, last segment {last}");
            };
            double expected = volume(0, 0);
            foreach (double last in new[] { 0.03, 0.005, 0.002 })
                foreach (double degrees in new[] { 10, 45, 60, 75, 195, 210 })
                    Assert.Equal(expected, volume(degrees, last), 2e-4 * expected);
        }

        // toes with an own slope for each side (vertical to horizontal) and points at the given places on the sides
        static TerrainSlopeDesign Sides(Func<Vector3d, Vector3d> place, bool local, bool withPoints, double length, params (SlopeToe.Sides Side, Vector3d[] Corners, double[] Slopes, (int Side, double At)[] Points)[] toes)
        {
            var d = Ground(place, TerrainSlopeDesign.Directions.Cut, local, length);
            foreach (var t in toes) {
                var points = new List<Vector3d>(); var slopes = new List<SlopeSpec>();
                bool closed = t.Side == SlopeToe.Sides.Outside;
                for (int i = 0; i < t.Slopes.Length; ++i) {
                    Vector3d a = t.Corners[i], b = t.Corners[(i + 1) % t.Corners.Length];
                    points.Add(place(a)); slopes.Add(SlopeSpec.Rise(t.Slopes[i]));
                    foreach (var extra in t.Points.Where(e => withPoints && e.Side == i)) { points.Add(place(a + extra.At * (b - a))); slopes.Add(SlopeSpec.Rise(t.Slopes[i])); }
                }
                if (closed == false) points.Add(place(t.Corners[t.Corners.Length - 1]));
                SlopeSpec[] all = slopes.ToArray();
                d.Toes.Add(new SlopeToe { Points = points, Closed = closed, Side = t.Side, CutStart = all, CutEnd = all, FillStart = all, FillEnd = all });
            }
            return d;
        }

        static readonly (int, double)[] None = new (int, double)[0];

        static TerrainSlopeDesign FacingToes(Func<Vector3d, Vector3d> place, bool local, bool withPoint)
        {
            return Sides(place, local, withPoint, 1,
                (SlopeToe.Sides.Left, new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0) }, new[] { 1.0 }, new[] { (0, 0.5) }),
                (SlopeToe.Sides.Right, new[] { new Vector3d(0.5, 1.2, 0), new Vector3d(3.5, 1.2, 0) }, new[] { 1.0 }, None));
        }

        static TerrainSlopeDesign FacingPads(Func<Vector3d, Vector3d> place, bool local, bool withPoint, double besides, double length = 1)
        {
            return Sides(place, local, withPoint, length,
                (SlopeToe.Sides.Outside, new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4.1, -1, 0), new Vector3d(-0.1, -1.1, 0) }, new[] { 1, besides, 1, besides }, new[] { (0, 0.5) }),
                (SlopeToe.Sides.Outside, new[] { new Vector3d(0.5, 0.8, 0), new Vector3d(3.5, 0.8, 0), new Vector3d(3.4, 1.9, 0), new Vector3d(0.6, 1.8, 0) }, new[] { 1.0, 1, 1, 1 }, None));
        }

        // the slope of the other toe starts on the line of this one: around the point its plane lies on that line too, and the whole tangle
        // there is taken as the point
        [Theory]
        [InlineData(300, true, new[] { 39, 48, 54, 63, 66 })]
        [InlineData(300, false, new[] { 12, 18, 24, 36 })]
        [InlineData(5712000, true, new[] { 15, 39, 60, 102 })]
        [InlineData(5712000, false, new[] { 6, 9, 12, 27 })]
        public void OnePoint_FacingToes(double origin, bool local, int[] degrees)
        {
            foreach (int k in degrees) {
                string what = $"{k}.65 degrees at {origin}, local {local}";
                double expected = Built(FacingToes(Turned(k + 0.65, origin), local, false), what);
                var d = FacingToes(Turned(k + 0.65, origin), local, true);
                Assert.Equal(expected, Built(d, what + ", with the point"), 1e-5 * expected);
                Assert.Equal(1, d.StraightPointCount);
                Assert.Equal(1, d.Attempts);
            }
        }

        // at a corner the plane on the design side of one side is part of the slope beside a steeper neighbour: it is not lowered there
        [Theory]
        [InlineData(300, false, new[] { 1 / 1.5, 2, 1 }, 2, 0.9482, new[] { 3, 12, 15, 21 })]
        [InlineData(300, true, new[] { 1 / 1.5, 2, 1 }, 2, 0.9482, new[] { 27, 33, 36, 45 })]
        [InlineData(5712000, false, new[] { 1 / 1.5, 2, 1 }, 2, 0.9482, new[] { 24, 27, 30, 45 })]
        [InlineData(300, false, new[] { 1.0, 2, 1 }, 2, 0.9482, new[] { 0, 3, 6, 12 })]            // (only the side before is another)
        [InlineData(300, true, new[] { 1.0, 1, 2 }, 1, 0.05, new[] { 21, 111, 129, 291 })]         // (only the side after)
        public void OnePoint_SidesOfDifferentSlopes(double origin, bool local, double[] rises, int side, double share, int[] degrees)
        {
            foreach (int k in degrees) {
                Func<bool, TerrainSlopeDesign> make = withPoint => Sides(Turned(k + 0.65, origin), local, withPoint, 1,
                    (SlopeToe.Sides.Outside, new[] { new Vector3d(1.48, 0.08, 0.0007637), new Vector3d(0.14, 1.34, -0.1041), new Vector3d(-2.22, -2.25, -0.05) }, rises, new[] { (side, share) }));
                string what = $"{k}.65 degrees at {origin}, local {local}";
                double expected = Built(make(false), what);
                var d = make(true);
                Assert.Equal(expected, Built(d, what + ", with the point"), 1e-4 * expected);
                Assert.Equal(1, d.StraightPointCount);
                Assert.Equal(1, d.Attempts);
            }
        }

        // the first and the last side of an open toe have no neighbour at the open end, also where the slopes at the two ends differ
        [Theory]
        [InlineData(300, false, true, new[] { 12, 18, 24 })]
        [InlineData(5712000, true, true, new[] { 6, 12, 18 })]
        [InlineData(300, false, false, new[] { 12, 18, 24 })]
        [InlineData(5712000, true, false, new[] { 6, 12, 18 })]
        public void OnePoint_EndsOfDifferentSlopes(double origin, bool local, bool atFirst, int[] degrees)
        {
            foreach (int k in degrees) {
                Func<bool, TerrainSlopeDesign> make = withPoint => Sides(Turned(k + 0.65, origin), local, withPoint, 1,
                    atFirst ? (SlopeToe.Sides.Left, new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(5, -1, 0), new Vector3d(5.5, -2.5, 0) }, new[] { 1.0, 1, 2 }, new[] { (0, 0.5) })
                            : (SlopeToe.Sides.Left, new[] { new Vector3d(-1.5, -2.5, 0), new Vector3d(-1, -1, 0), new Vector3d(0, 0, 0), new Vector3d(4, 0, 0) }, new[] { 2.0, 1, 1 }, new[] { (2, 0.5) }),
                    (SlopeToe.Sides.Right, new[] { new Vector3d(0.5, 1.2, 0), new Vector3d(3.5, 1.2, 0) }, new[] { 1.0 }, None));
                string what = $"{k}.65 degrees at {origin}, first side {atFirst}";
                double expected = Built(make(false), what);
                var d = make(true);
                Assert.Equal(expected, Built(d, what + ", with the point"), 1e-4 * expected);
                Assert.Equal(1, d.Attempts);
            }
        }

        // an exception of the first run is a refusal, so the second run follows; an exception of both leaves the first one's message
        [Fact]
        public void TheFirstRunThrows_TheSecondBuilds()
        {
            double expected = Built(FacingToes(Turned(39.65, 300), true, true), "nothing thrown");
            var d = FacingToes(Turned(39.65, 300), true, true);
            int builds = 0;
            d.AfterSimplify = map => { if (++builds == 1) throw new InvalidOperationException("thrown by the test"); };
            Assert.Equal(expected, Built(d, "thrown once"), 1e-4 * expected);
            Assert.True(builds > 1);

            builds = 0;
            d.AfterSimplify = map => { throw new InvalidOperationException("thrown by the test, build " + ++builds); };
            Assert.False(d.Compute());
            Assert.Equal(3, builds);       // (the first run, the other strips, each segment's own planes)
            Assert.Equal(TerrainSlopeDesign.Statuses.Failed, d.Status);
            Assert.Contains("build 1", d.Message);
        }

        // the composite of both runs fails, which keeps the slope surface: it is the first run's, as where the second run stops at its first build
        [Theory]
        [InlineData(300, true)]
        [InlineData(5712000, false)]
        public void BothRunsRefused_TheResultsOfTheFirstStay(double origin, bool local)
        {
            const int BuildsOfTheFirst = 4;
            var d = Design("closed", NearEnds, Turned(75.65, origin), local: local);
            int builds = 0;
            bool stops = false;
            d.AfterSimplify = map => { if (++builds > BuildsOfTheFirst && stops) throw new InvalidOperationException("thrown by the test"); };
            SlopeComposite.ThrowOnBuildForTests = () => true;
            try {
                Assert.False(d.Compute());
                Assert.Equal(3 * BuildsOfTheFirst, builds);
                Assert.True(d.Status == TerrainSlopeDesign.Statuses.CompositeFailed, d.Status + " " + d.Message);
                DMesh3 surface = d.SlopeSurface;
                double volume = d.Volume;
                Assert.True(volume > 0);
                Func<string> diagnostics = () => FormattableString.Invariant($"{d.UsedSlopeMargin:R} {d.UsedToeLowering:R} {d.UsedMinFeatureSize:R} {d.MaxSlopeRatio:R} {d.MergedPositions} {d.MaxMergeDistance:R} {d.NeedleFlips} {string.Join(",", d.ProblemTriangles)} | {string.Join(" ", d.AttemptProblemAltitudes.Select(l => string.Join(",", l)))}");
                string ofTheFirst = diagnostics();
                builds = 0; stops = true;
                Assert.False(d.Compute());
                Assert.Equal(BuildsOfTheFirst + 2, builds);
                Assert.True(d.Status == TerrainSlopeDesign.Statuses.CompositeFailed, d.Status + " " + d.Message);
                Assert.Equal(ofTheFirst, diagnostics());
                Assert.Equal(volume, d.Volume);
                Assert.Equal("", Invariance.Difference(surface, d.SlopeSurface));
            } finally { SlopeComposite.ThrowOnBuildForTests = null; }
        }

        // two closed toes face each other. With one slope all round the plane on the design side is lowered, and one attempt does; beside a side
        // of another slope it is not at first, and only the second run, where it is, builds these
        [Theory]
        [InlineData(300, true, 1, new[] { 12, 24, 30, 36 })]
        [InlineData(300, false, 1, new[] { 12, 18, 24, 27 })]
        [InlineData(5712000, false, 1, new[] { 6, 12, 18, 27 })]
        [InlineData(300, true, 2, new[] { 12, 90, 192, 270 })]
        [InlineData(300, false, 2, new[] { 12, 18, 99, 192 })]
        [InlineData(5712000, false, 2, new[] { 6, 9, 12, 183 })]
        public void OnePoint_FacingClosedToes(double origin, bool local, double besides, int[] degrees)
        {
            foreach (int k in degrees) {
                string what = $"{k}.65 degrees at {origin}, local {local}";
                double expected = Built(FacingPads(Turned(k + 0.65, origin), local, false, besides), what);
                var d = FacingPads(Turned(k + 0.65, origin), local, true, besides);
                Assert.Equal(expected, Built(d, what + ", with the point"), 1e-4 * expected);
                Assert.True(besides == 1 ? d.Attempts <= 2 : d.Attempts > 2, what + ": " + d.Attempts);
                var first = d.Composite;
                int attempts = d.Attempts;
                Assert.Equal(d.Volume, Built(d, what + ", again"));     // (the second run leaves nothing behind)
                Assert.Equal(attempts, d.Attempts);
                Assert.Equal("", Invariance.Difference(first, d.Composite));
            }
        }

        // a toe that runs partly on level ground at its own height, cut and fill together: the point inside it refuses no direction
        [Theory]
        [InlineData(0.5, false)]
        [InlineData(1.5, false)]
        [InlineData(0.5, true)]
        public void OnePoint_PartlyLevelGroundAtToeHeight_CutAndFill(double ratio, bool facing)
        {
            const int N = 24;
            var refused = new List<string>();
            for (int k = 0; k < 24; ++k) {
                var place = Turned(15 * k + 0.65, 5712000);
                var ground = new DMesh3();
                for (int x = 0; x <= N; ++x)
                    for (int y = 0; y <= N; ++y)
                        ground.AppendVertex(place(new Vector3d(x, y, 100 + (facing ? 0.25 * Math.Max(0, x - 12) * (1 + 0.2 * ((x * 7 + y * 3) % 3)) : x < 9 ? 0 : x < 15 ? -0.5 : 0.5))));
                for (int x = 0; x < N; ++x)
                    for (int y = 0; y < N; ++y) {
                        int p = x * (N + 1) + y, q = p + N + 1;
                        ground.AppendTriangle(p, q, q + 1);
                        ground.AppendTriangle(p, q + 1, p + 1);
                    }
                var d = new TerrainSlopeDesign() { Terrain = ground, Tolerance = 0.01, BuildComposite = true, LocalFrame = true, Direction = TerrainSlopeDesign.Directions.Auto };
                d.Toes.Add(SlopeToe.Constant(new List<Vector3d>() { place(new Vector3d(5, 6, 100)), place(new Vector3d(12, 6, 100)), place(new Vector3d(19, 6, 100)) },
                    false, SlopeToe.Sides.Right, SlopeSpec.Ratio(ratio)));
                if (facing)
                    d.Toes.Add(SlopeToe.Constant(new List<Vector3d>() { place(new Vector3d(5, 19, 100)), place(new Vector3d(12, 19, 100)), place(new Vector3d(19, 19, 100)) },
                        false, SlopeToe.Sides.Left, SlopeSpec.Ratio(ratio)));
                if (d.Compute() == false) { refused.Add($"{15 * k}: {d.Status} {d.Message}"); continue; }
                Assert.True(d.CutVolume > 0.1 && (facing || d.FillVolume > 0.1), $"{15 * k}: {d.CutVolume} {d.FillVolume}");
            }
            Assert.True(refused.Count == 0, string.Join("\n", refused));
        }

        // a fine Tolerance at map coordinates: with the planes of the whole stretch no realization is manifold, in either choice of the strips (Failed); each segment's own planes build it, as before the stretches
        [Theory]
        [InlineData(59.631363, 0.5, true, true, 17, 7, 0.0, 6.683439)]
        [InlineData(228.281425, 1.5, false, false, 10, 4, 0.0, 7.459790)]
        [InlineData(84.581967, 3.0, true, false, 8, 5, 0.0035455, 7.465893)]
        public void OnePoint_FineTolerance_EachSegmentsOwnPlanes(double degrees, double ratio, bool cut, bool local, int split, int wide, double thick, double share)
        {
            const double Origin = 5712000; double sign = cut ? 1 : -1;
            TerrainSlopeDesign Make(bool withPoint, double scale = 1, double angle = 0)
            {
                double a = (degrees + angle) * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a);
                Vector3d F(double x, double y, double z) => scale * new Vector3d(0.7 * Origin + c * x - s * y, Origin + s * x + c * y, 100 + z);
                // level with the toe up to split, then on the slope with a thin layer to remove or to fill
                double H(int x, int y) => y <= 6 || x < split ? 0 : y - 6 <= wide ? sign * ((y - 6) / ratio + thick) : sign * (wide / ratio + thick - 0.5 * (y - 6 - wide));
                var m = new DMesh3();
                for (int x = 0; x <= 24; ++x) for (int y = 0; y <= 24; ++y) m.AppendVertex(F(x, y, H(x, y)));
                for (int x = 0; x < 24; ++x) for (int y = 0; y < 24; ++y) { int p = x * 25 + y, q = p + 25; m.AppendTriangle(p, q, q + 1); m.AppendTriangle(p, q + 1, p + 1); }
                var d = new TerrainSlopeDesign { Terrain = m, Tolerance = 0.001 * scale, BuildComposite = true, LocalFrame = local, Direction = cut ? TerrainSlopeDesign.Directions.Cut : TerrainSlopeDesign.Directions.Fill };
                var toe = new List<Vector3d> { F(5, 6, 0), F(19, 6, 0) }; if (withPoint) toe.Insert(1, F(5 + share, 6, 0));
                d.Toes.Add(SlopeToe.Constant(toe, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(ratio)));
                return d;
            }
            int refused = 0;
            for (int k = 0; k < 6; ++k) {
                TerrainSlopeDesign plain = Make(false, 1, 3 * k), with = Make(true, 1, 3 * k), own = Make(true, 1, 3 * k); own.NoStraightRuns = true;
                plain.Compute(); own.Compute(); with.Compute();
                if (own.Status == TerrainSlopeDesign.Statuses.Success) Assert.True(with.Status == TerrainSlopeDesign.Statuses.Success, $"{k}: {with.Status} {with.Message}"); else ++refused;
                if (plain.Status == TerrainSlopeDesign.Statuses.Success && with.Status == TerrainSlopeDesign.Statuses.Success) Assert.InRange(with.Volume - plain.Volume, -0.01, 0.01);      // (Tolerance on 14 m x 7 m is ten times that)
                if (k > 0 || with.Status != TerrainSlopeDesign.Statuses.Success) continue;
                Assert.False(with.NoStraightRuns);
                Assert.Equal(1, with.StraightPointCount);       // (the stretches are back for a further round, of RequiredCatchLineAccuracy or a higher cap)
                var first = new DMesh3(with.Composite); Assert.True(with.Compute(), with.Message); Assert.Equal("", Invariance.Difference(first, with.Composite));
                var scaled = Make(true, 1024); Assert.True(scaled.Compute(), scaled.Message); MeshTransforms.Scale(scaled.Composite, 1.0 / 1024); Assert.Equal("", Invariance.Difference(first, scaled.Composite));
            }
            Assert.True(refused < 6);
        }

        // a second run that builds leaves nothing of the refusal before it, and one that is refused leaves the first run's problem triangles and numbers
        [Fact]
        public void SecondRun_TheDiagnosticsAreOfTheRunThatCounts()
        {
            var d = FacingPads(Turned(12.65, 300), true, true, 2);
            int builds = 0, last = int.MaxValue;
            d.AfterSimplify = map => { if (++builds >= last) throw new InvalidOperationException("thrown by the test"); };
            Built(d, "the second run builds");
            Assert.Empty(d.ProblemTriangles);
            Assert.Empty(d.AttemptProblemAltitudes);

            last = builds; builds = 0;       // (the build that passed is of the second run)
            Assert.False(d.Compute());
            Assert.Equal(last + 1, builds);     // (the third run stops at its first build)
            Assert.Equal(TerrainSlopeDesign.Statuses.SlopeViolation, d.Status);
            Assert.NotEmpty(d.ProblemTriangles);
            Assert.NotEmpty(d.AttemptProblemAltitudes);
        }

        [Fact]
        public void OnePoint_FacingClosedToes_Pow2Scales_BitForBit()
        {
            Func<Vector3d, Vector3d> own = Turned(12.65, 300);
            var r = FacingPads(own, true, true, 2);
            double expected = Built(r, "own scale");
            Assert.True(r.Attempts > 1);
            foreach (string name in new[] { "scale 2^-10", "scale 2^10" }) {
                Similarity s = Similarity.ByName(name);
                var d = FacingPads(p => s.Apply(own(p)), true, true, 2, s.Scale);
                Assert.Equal(expected * s.Scale * s.Scale * s.Scale, Built(d, name));
                Assert.Equal(r.Attempts, d.Attempts);
                Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
            }
        }

        [Fact]
        public void Reuse_GivesTheSame()
        {
            var d = Design("closed", NearEnds, Turned(34.65, 300), local: true);
            Built(d, "first");
            var first = d.Composite;
            Built(d, "second");
            Assert.Equal("", Invariance.Difference(first, d.Composite));
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation);
            Func<Vector3d, Vector3d> own = Turned(34.65, 0);
            foreach (string toe in new[] { "climbing", "closed" }) {
                var r = Design(toe, NearEnds, own); var d = Design(toe, NearEnds, p => s.Apply(own(p)), length: s.Scale);
                double expected = Built(r, toe), cube = s.Scale * s.Scale * s.Scale;
                Assert.Equal(expected, Built(d, toe + ", " + name) / cube, 5e-4 * expected);     // (the facets of the ends turn with the grid of directions)
                if (s.IsExact == false) continue;
                Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
                Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
                Assert.Equal(expected * cube, d.Volume);
            }
        }

        // the start of a ramp is a point on a straight side of the toe. These directions (a ramp around a corner) needed 3 to 6 attempts or were left
        // with needles while the two parts of the side had their own planes (TerrainSlopeRampRotationRegressionTests); 0 is the plain case
        [Theory]
        [InlineData(0)]
        [InlineData(13)]
        [InlineData(100)]
        [InlineData(117)]
        [InlineData(127)]
        [InlineData(301)]
        public void RampAroundACorner_NeedsOneAttempt_AndHasNoNeedles(int degrees)
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(degrees, straightSideInParts: false);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(1, d.StraightPointCount);
            Assert.Equal(1, d.Attempts);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
            TerrainSlopeRampTests.AssertRamps(d);
        }

        [Fact]
        public void RampAroundACorner_Pow2Scales_BitForBit()
        {
            var r = TerrainSlopeRampRotationRegressionTests.Make(301, straightSideInParts: false);
            Assert.True(r.Compute(), r.Message);
            foreach (string name in new[] { "scale 2^-10", "scale 2^10" }) {
                Similarity s = Similarity.ByName(name);
                var d = TerrainSlopeRampRotationRegressionTests.Make(301, s, false);
                Assert.True(d.Compute(), name + " " + d.Message);
                Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
            }
        }

        // every direction of the ramp around a corner: Success and the ramp's own oracle. 14 of 360 keep triangles below the area of
        // FindDefects (51 while the side was in parts). Nightly: 360 designs of about 1 s are the check
        static readonly HashSet<int> Needles = new HashSet<int> { 46, 57, 118, 136, 139, 208, 212, 217, 223, 241, 274, 280, 319, 332 };

        public static IEnumerable<object[]> Shards() => Enumerable.Range(0, 72).Select(i => new object[] { i });

        [Theory]
        [MemberData(nameof(Shards))]
        [Trait("Category", "Nightly")]
        public void RampAroundACorner_EveryDegree(int shard)
        {
            for (int degrees = 5 * shard; degrees < 5 * shard + 5; ++degrees) {
                var d = TerrainSlopeRampRotationRegressionTests.Make(degrees, straightSideInParts: false);
                Assert.True(d.Compute(), degrees + ": " + d.Status + " " + d.Message);
                TerrainSlopeRampTests.AssertRamps(d);
                var expected = MeshRobustRepair.Defects.NotClosed | (Needles.Contains(degrees) ? MeshRobustRepair.Defects.DegenerateTriangles : 0);
                Assert.True(expected == MeshRobustRepair.FindDefects(d.SlopeSurface), degrees + ": " + MeshRobustRepair.FindDefects(d.SlopeSurface));
            }
        }
    }
}
