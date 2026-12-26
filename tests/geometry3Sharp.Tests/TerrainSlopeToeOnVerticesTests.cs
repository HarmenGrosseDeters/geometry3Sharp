using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign with toes along terrain vertices or edges, turned and moved together with the terrain (#4110): the toe then
    /// misses the vertices by rounding, and the crossings with all terrain edges at a vertex are closer together than an ulp of the
    /// coordinates. Also a toe through the origin (LocalFrame puts it there), where the coordinates' own ulps are far smaller than
    /// the rounding of a crossing.
    /// </summary>
    public class TerrainSlopeToeOnVerticesTests
    {
        // the toes, on a grid of 1 m: along grid edges, along the diagonal edges, through every second vertex, and off the grid
        static readonly double[][] Toes = { new[] { 10.3, 10, 20.3, 10 }, new[] { 10.3, 10.3, 18.6, 18.6 }, new[] { 10.4, 10.2, 20.8, 15.4 }, new[] { 10.3, 10.3, 20.3, 10.3 } };

        static TerrainSlopeDesign Design(int toe, bool closed, TerrainSlopeDesign.Directions direction, bool local, Func<Vector3d, Vector3d> place, double length = 1)
        {
            const int n = 33;
            var t = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) t.AppendVertex(place(new Vector3d(i, j, 91 + (i * 7 + j * 3) % 5 * 0.2)));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int k = j * n + i;
                    t.AppendTriangle(k, k + 1, k + n + 1); t.AppendTriangle(k, k + n + 1, k + n);
                }
            double z = direction == TerrainSlopeDesign.Directions.Fill ? 94 : direction == TerrainSlopeDesign.Directions.Cut ? 88 : 91.3;
            double[] q = Toes[toe];
            var a = new Vector3d(q[0], q[1], z); var b = new Vector3d(q[2], q[3], z);
            var p = new List<Vector3d> { a, b };
            if (closed) {
                Vector2d side = (b.xy - a.xy).Normalized.Perp * -5;
                p.Add(b + new Vector3d(side.x, side.y, 0)); p.Add(a + new Vector3d(side.x, side.y, 0));
            }
            var d = new TerrainSlopeDesign { Terrain = t, Tolerance = 0.05 * length, BuildComposite = true, Direction = direction, LocalFrame = local };
            d.Toes.Add(SlopeToe.Constant(p.Select(place).ToList(), closed, closed ? SlopeToe.Sides.Outside : SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
            return d;
        }

        static Func<Vector3d, Vector3d> Turned(double degrees, double origin)
        {
            double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
            return v => new Vector3d(0.7 * origin + c * v.x - s * v.y, origin + s * v.x + c * v.y, v.z);
        }

        // no two vertices of the composite at one place with heights that differ by rounding only (a crack)
        static void AssertNoCrack(TerrainSlopeDesign d, double length, string what)
        {
            foreach (var g in d.Composite.Vertices().GroupBy(v => v.xy)) {
                var z = g.Select(v => v.z).OrderBy(x => x).ToList();
                for (int i = 1; i < z.Count; ++i) Assert.True(z[i] - z[i - 1] > 1e-6 * length, $"{what}: two vertices at {g.Key}, {z[i] - z[i - 1]} apart");
            }
        }

        // refused in about a third (near the origin) and a tenth (far from it) of these positions before
        [Theory]
        [InlineData(0, false)]
        [InlineData(0, true)]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(2, false)]
        [InlineData(2, true)]
        [InlineData(3, false)]
        [InlineData(3, true)]
        public void Turned_TheSameSlope(int toe, bool closed)
        {
            foreach (var direction in new[] { TerrainSlopeDesign.Directions.Cut, TerrainSlopeDesign.Directions.Fill, TerrainSlopeDesign.Directions.Auto }) {
                var straight = Design(toe, closed, direction, false, Turned(0, 0));
                Assert.True(straight.Compute(), straight.Message);
                foreach (double origin in new[] { 0, 300.0, 5712000 })
                    foreach (int degrees in new[] { 10, 25, 40, 55, 70, 75 }) {
                        string what = $"{direction}, {degrees} degrees at {origin}";
                        var d = Design(toe, closed, direction, origin > 0 && degrees % 2 == 0, Turned(degrees, origin));
                        Assert.True(d.Compute(), $"{what}: {d.Status} {d.Message}");
                        // (a closed toe has round corners, whose facets lie differently in each turned frame)
                        double tol = closed ? 1e-3 : 1e-6;
                        Assert.Equal(straight.CutVolume, d.CutVolume, tol * (1 + straight.CutVolume));
                        Assert.Equal(straight.FillVolume, d.FillVolume, tol * (1 + straight.FillVolume));
                        TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
                        AssertNoCrack(d, 1, what);
                    }
            }
        }

        static Similarity ZUp(string name)
        {
            Similarity s = Similarity.ByName(name);
            return s.IsRotated ? new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation) : s;
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities_AToeAlongATerrainEdge(string name)
        {
            // (already turned in its own frame, so that the 2^k scales see the repeated builds and the exact crossings too)
            Similarity s = ZUp(name);
            Func<Vector3d, Vector3d> own = Turned(40, 0);
            foreach (var direction in new[] { TerrainSlopeDesign.Directions.Cut, TerrainSlopeDesign.Directions.Auto }) {
                var r = Design(0, false, direction, false, own);
                var d = Design(0, false, direction, s.Scale < 0.01 && s.Translation != Vector3d.Zero, p => s.Apply(own(p)), s.Scale);
                Assert.True(r.Compute(), r.Message);
                Assert.True(d.Compute(), d.Status + " " + d.Message);
                AssertNoCrack(d, s.Scale, name);
                double cube = s.Scale * s.Scale * s.Scale;
                Assert.Equal(r.CutVolume, d.CutVolume / cube, 1e-5 * (1 + r.CutVolume));
                Assert.Equal(r.FillVolume, d.FillVolume / cube, 1e-5 * (1 + r.FillVolume));
                if (s.IsExact == false) continue;
                Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
                Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
                Assert.Equal(r.Volume * cube, d.Volume);
            }
        }

        [Fact]
        public void Reuse_GivesTheSame()
        {
            var d = Design(0, false, TerrainSlopeDesign.Directions.Auto, false, Turned(40, 0));
            Assert.True(d.Compute(), d.Message);
            var first = d.Composite;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal("", Invariance.Difference(first, d.Composite));
        }

        // where the toe runs along a terrain edge, the cut ends and the fill starts at the terrain's crossing of the toe's height: the two
        // edges are parallel up to rounding, and their crossing's place and its height on the terrain were of two places up to metres apart
        [Fact]
        public void Auto_TheCutEndsWhereTheTerrainCrossesTheToe()
        {
            foreach (int degrees in new[] { 10, 15, 20, 25, 30, 65 }) {
                var d = Design(0, false, TerrainSlopeDesign.Directions.Auto, false, Turned(degrees, 0));
                Assert.True(d.Compute(), $"{degrees}: {d.Status} {d.Message}");
                Assert.NotEmpty(d.CatchLines);
                Func<Vector3d, Vector3d> back = Turned(-degrees, 0);
                var ends = d.CatchLines.SelectMany(l => new[] { l.Points[0], l.Points[l.Points.Count - 1] }).Select(back).Where(p => Math.Abs(p.y - 10) < 1e-6).ToList();
                Assert.NotEmpty(ends);
                foreach (Vector3d p in ends) {
                    // the terrain along the edge y = 10: straight between its vertices
                    double x = Math.Floor(p.x), h0 = (x * 7 + 30) % 5 * 0.2, h1 = ((x + 1) * 7 + 30) % 5 * 0.2;
                    if (p.x > 10.3 + 1e-6 && p.x < 20.3 - 1e-6) Assert.Equal(91.3, 91 + h0 + (p.x - x) * (h1 - h0), 1e-6);
                }
            }
        }

        // a toe not quite along the terrain edge: the crossing is still off by up to centimetres if it is computed from rounded products
        [Theory]
        [InlineData(2e-11)]
        [InlineData(1e-10)]
        [InlineData(1e-9)]
        public void Auto_ToeNearlyAlongATerrainEdge_TheCutEndsWhereTheTerrainCrossesTheToe(double off)
        {
            int crossings = 0;
            foreach (int degrees in new[] { 10, 15, 20, 25, 30, 40, 50, 65 }) {
                Func<Vector3d, Vector3d> place = Turned(degrees, 0), back = Turned(-degrees, 0);
                var d = Design(0, false, TerrainSlopeDesign.Directions.Auto, false, place);
                d.Toes.Clear();
                d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { place(new Vector3d(10.3, 10 - off / 2, 91.3)), place(new Vector3d(20.3, 10 + off / 2, 91.3)) },
                                             false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                Assert.True(d.Compute(), $"{degrees}: {d.Status} {d.Message}");
                foreach (Vector3d p in d.CatchLines.SelectMany(l => new[] { l.Points[0], l.Points[l.Points.Count - 1] }).Select(back).Where(p => Math.Abs(p.y - 10) < 1e-6)) {
                    double x = Math.Floor(p.x), h0 = (x * 7 + 30) % 5 * 0.2, h1 = ((x + 1) * 7 + 30) % 5 * 0.2;
                    if (p.x < 10.3 + 1e-6 || p.x > 20.3 - 1e-6) continue;
                    Assert.Equal(91.3, 91 + h0 + (p.x - x) * (h1 - h0), 1e-7);
                    crossings++;
                }
            }
            Assert.True(crossings > 0);
        }
    }
}
