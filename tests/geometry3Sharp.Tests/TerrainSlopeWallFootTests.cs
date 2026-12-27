// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign with Direction Auto and a toe that starts at the foot of a wall, a hair above or below the ground
    /// (#3870): the wall rises above the slope surface again beyond the catch line and stays, but the snap certificate
    /// compared it with the slope there and refused the design ("changed the surface by up to 3"). Also a second false alarm of
    /// the certificate, at the terrain's outer edge.
    /// </summary>
    public class TerrainSlopeWallFootTests
    {
        const double Side = 12;

        // flat ground at z = 50 with a block 1 m beside the toe's start (5, 5), wall high (or deep), turned about z, moved
        // by origin; the toe goes away from the block to (2, 8), off above the ground
        static TerrainSlopeDesign Design(double wall, double off, double degrees, double origin, TerrainSlopeDesign.Directions direction = TerrainSlopeDesign.Directions.Auto,
                                         Func<Vector3d, Vector3d> map = null, double length = 1)
        {
            Matrix3d turn = PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, degrees);
            Func<double, double, double, Vector3d> at = (x, y, z) => {
                Vector3d p = turn * new Vector3d(x, y, 0) + new Vector3d(origin, origin, 50 + z);
                return map == null ? p : map(p);
            };
            int n = (int)Side;
            var t = new DMesh3();
            for (int x = 0; x <= n; ++x)
                for (int y = 0; y <= n; ++y) t.AppendVertex(at(x, y, x >= 6 && x <= 8 && y >= 3 && y <= 7 ? wall : 0));
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y) {
                    int p = x * (n + 1) + y, r = p + n + 1;
                    t.AppendTriangle(p, r, r + 1); t.AppendTriangle(p, r + 1, p + 1);
                }
            var d = new TerrainSlopeDesign() { Terrain = t, Tolerance = 0.05 * length, BuildComposite = true, LocalFrame = origin > 1000, Direction = direction };
            d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(5, 5, off), at(2, 8, off) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
            d.Compute();
            return d;
        }

        // built, the wall left, the composite a sound cover of the whole area whose volume over the terrain is fill - cut
        static void Built(TerrainSlopeDesign d, string what, double length = 1, double tolerance = 1e-6, int left = 1)
        {
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, $"{what}: {d.Status} {d.Message}");
            Assert.True(d.TerrainLeftAtToe.Count == left && d.Message.Contains("TerrainLeftAtToe") == left > 0, $"{what}: {d.TerrainLeftAtToe.Count} walls named: {d.Message}");
            Assert.True(d.Composite.CheckValidity(true, FailMode.ReturnOnly), $"{what}: not valid");
            double area = 0, volume = 0;
            foreach (DMesh3 m in new[] { d.Composite, d.Terrain }) {
                double sign = m == d.Composite ? 1 : -1;
                double z0 = d.Terrain.GetVertex(0).z;
                foreach (int tid in m.TriangleIndices()) {
                    Vector3d a = m.GetTriVertex(tid, 0), b = m.GetTriVertex(tid, 1), c = m.GetTriVertex(tid, 2);
                    double s = (b.xy - a.xy).Cross(c.xy - a.xy) / 2;
                    Assert.True(ExactPredicates.Orient2d(a.xy, b.xy, c.xy) >= 0, $"{what}: a triangle is turned over");
                    if (sign > 0) area += s;
                    volume += sign * s * ((a.z + b.z + c.z) / 3 - z0);
                }
            }
            double l2 = length * length;
            Assert.Equal(Side * Side, area / l2, 1e-6);
            Assert.Equal((d.FillVolume - d.CutVolume) / (l2 * length), volume / (l2 * length), tolerance);
        }

        [Theory]
        [InlineData(3, 1e-5, 0.65, 300)]
        [InlineData(3, 1e-3, 130.65, 0)]
        [InlineData(3, 1e-3, 100.65, 300)]
        [InlineData(3, 1e-5, 220.65, 500000)]
        [InlineData(-2, -1e-5, 30.65, 300)]
        [InlineData(-2, -1e-3, 160.65, 0)]
        [InlineData(-2, -1e-3, 240.65, 300)]
        [InlineData(-2, -1e-3, 350.65, 500000)]
        public void WallThatStays_IsNoDeviation(double wall, double off, double degrees, double origin)
        {
            TerrainSlopeDesign d = Design(wall, off, degrees, origin);
            Built(d, "auto");
            // (the same work as each direction alone, which moves no catch points at a partner)
            Assert.Equal(Design(wall, off, degrees, origin, TerrainSlopeDesign.Directions.Cut).CutVolume, d.CutVolume, 1e-6);
            Assert.Equal(Design(wall, off, degrees, origin, TerrainSlopeDesign.Directions.Fill).FillVolume, d.FillVolume, 1e-6);
        }

        // the wall 0.025 above the slope: less than Tolerance (it is not named), but more than the budget leaves for the
        // moves of catch points (0.014)
        [Fact]
        public void LowWall_IsNoDeviation()
        {
            Built(Design(1.44, 1e-3, 100.65, 300), "auto", left: 0);
        }

        [Fact]
        public void ComputeTwice_IsTheSame()
        {
            TerrainSlopeDesign d = Design(3, 1e-3, 100.65, 300);
            var first = new DMesh3(d.Composite);
            d.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, d.Status);
            Assert.Equal("", Invariance.Difference(first, d.Composite));
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, 31), s.Translation);
            TerrainSlopeDesign r = Design(-2, -1e-5, 30.65, 300), d = Design(-2, -1e-5, 30.65, 300, map: p => s.Apply(p), length: s.Scale);
            Built(r, "reference");
            // (map coordinates without LocalFrame: each height is rounded to 1e-9, each position likewise, on 100 m2)
            Built(d, name, s.Scale, name == "utm" ? 1e-4 : 1e-6);
            if (s.IsExact) Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
        }

        // rough ground of 10 m x 10 m near whose edge the slope runs out of the terrain: corners of the slope part lie on
        // the turned edge, rounded across it, next to moved catch points. The certificate found no terrain there and
        // refused the design ("changed the surface by up to Infinity")
        [Theory]
        [InlineData(399, TerrainSlopeDesign.Statuses.NoDaylight)]
        [InlineData(1268, TerrainSlopeDesign.Statuses.NoDaylight)]
        [InlineData(2297, TerrainSlopeDesign.Statuses.NoDaylight)]
        [InlineData(4288, TerrainSlopeDesign.Statuses.Success)]
        public void CornerRoundedAcrossTheTerrainsEdge(int seed, TerrainSlopeDesign.Statuses expected)
        {
            var r = new Random(seed);
            Matrix3d turn = PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, r.Next(360) + 0.65);
            double origin = new[] { 0.0, 300, 500000 }[r.Next(3)];
            Func<double, double, double, Vector3d> at = (x, y, z) => turn * new Vector3d(x, y, 0) + new Vector3d(origin, origin, 50 + z);
            const int n = 10;
            var t = new DMesh3();
            for (int x = 0; x <= n; ++x)
                for (int y = 0; y <= n; ++y) t.AppendVertex(at(x, y, (r.Next(5) + (r.Next(3) == 0 ? r.Next(50) : 0)) / 10.0));
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y) {
                    int p = x * (n + 1) + y, q = p + n + 1;
                    t.AppendTriangle(p, q, q + 1); t.AppendTriangle(p, q + 1, p + 1);
                }
            double h = 0.1 * r.Next(5);
            var d = new TerrainSlopeDesign() { Terrain = t, Tolerance = 0.05, BuildComposite = true, LocalFrame = origin > 1000 };
            d.Direction = TerrainSlopeDesign.Directions.Auto;
            d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(3, 2, h), at(7, 2, h) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(0.5)));
            d.Compute();
            Assert.True(d.Status == expected, d.Status + " " + d.Message);
        }
    }
}
