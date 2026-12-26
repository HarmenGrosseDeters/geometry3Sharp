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
