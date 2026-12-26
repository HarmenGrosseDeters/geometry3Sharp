using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign with Direction Auto where the ground crosses the toe's height exactly at terrain vertices or along terrain
    /// edges (#3870): the cut and the fill meet on the toe there, and both reached over the terrain points between them.
    /// </summary>
    public class TerrainSlopeAutoContourTests
    {
        const double ToeZ = 100;

        // an even ground of 40 m x 40 m that has the toe's height on the grid line at 30, rising along x or y, and a toe that crosses it three times
        static TerrainSlopeDesign Rising(double grade, bool alongX, Func<Vector3d, Vector3d> place, TerrainSlopeDesign.Directions direction = TerrainSlopeDesign.Directions.Auto,
                                         bool local = false, double length = 1)
        {
            const int n = 41;
            var terrain = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) terrain.AppendVertex(place(new Vector3d(i, j, ToeZ + ((alongX ? i : j) - 30) * grade)));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int v = j * n + i;
                    bool up = ((i + j) & 1) == 0;
                    terrain.AppendTriangle(v, v + 1, up ? v + n + 1 : v + n);
                    terrain.AppendTriangle(up ? v : v + 1, v + n + 1, v + n);
                }
            var toe = new[] { new Vector3d(9, 29, ToeZ), new Vector3d(17, 29, ToeZ), new Vector3d(22, 34, ToeZ), new Vector3d(28, 28, ToeZ), new Vector3d(36, 34, ToeZ) };
            return new TerrainSlopeDesign() {
                Toes = { SlopeToe.Constant(toe.Select(place).ToList(), false, SlopeToe.Sides.Right, SlopeSpec.Ratio(2)) },
                Terrain = terrain, Direction = direction, Tolerance = 0.01 * length, BuildComposite = true, LocalFrame = local
            };
        }

        static Func<Vector3d, Vector3d> Turned(double degrees, double origin)
        {
            Matrix3d m = PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, degrees);
            return v => { Vector3d p = m * v; return new Vector3d(p.x + 0.7 * origin, p.y + origin, p.z); };
        }

        static void Built(TerrainSlopeDesign d, string where)
        {
            Assert.True(d.Compute(), where + ": " + d.Status + " " + d.Message);
            Assert.Equal("", d.Message);
            Assert.True(d.MaxSlopeRatio <= 1);
            double step = d.Direction == TerrainSlopeDesign.Directions.Auto ? 0.5 * Math.Min(d.AutoCut.UsedToeLowering, d.AutoFill.UsedToeLowering) : double.NaN;
            TerrainSlopeCatchLineTests.AssertComposite(d, false, step);
        }

        // the ground's contour at the toe's height goes through terrain vertices on the toe (along y) or through its edges (along x)
        [Theory]
        [InlineData(0.02, false, 0)]
        [InlineData(0.05, true, 0)]
        [InlineData(0.05, false, 300)]
        [InlineData(0.1, true, 300)]
        [InlineData(0.1, true, 5712000)]
        [InlineData(0.2, false, 5712000)]
        public void ContourOnTerrainPoints_CutAndFillAsAlone(double grade, bool alongX, double origin)
        {
            foreach (double degrees in new[] { 0, 45, 60, 150 })
                foreach (bool local in new[] { false, true }) {
                    string where = $"{degrees} degrees, LocalFrame {local}";
                    var d = Rising(grade, alongX, Turned(degrees, origin), local: local);
                    Built(d, where);
                    // each part is the one of a design of its own
                    var cut = Rising(grade, alongX, Turned(degrees, origin), TerrainSlopeDesign.Directions.Cut, local);
                    var fill = Rising(grade, alongX, Turned(degrees, origin), TerrainSlopeDesign.Directions.Fill, local);
                    Built(cut, where + ", cut"); Built(fill, where + ", fill");
                    Assert.Equal(cut.Volume, d.CutVolume, 1e-4 * cut.Volume);
                    Assert.Equal(fill.Volume, d.FillVolume, 1e-3 * fill.Volume);
                }
        }

        // real ground stored in coarse steps (here 0.1 m) has many points exactly at a toe's height. These 12 of the first 60 seeds were refused
        [Fact]
        public void RoughGroundInSteps()
        {
            foreach (int seed in new[] { 6, 7, 16, 22, 23, 25, 26, 33, 36, 38, 40, 55 }) {
                var r = new Random(seed);
                double[] w = { r.NextDouble(), r.NextDouble(), 0.05 + 0.1 * r.NextDouble() };
                var d = Rising(0.02, false, v => new Vector3d(v.x + 632117.25, v.y + 5712043.5, v.z));
                foreach (int v in d.Terrain.VertexIndices().ToList()) {
                    Vector3d p = d.Terrain.GetVertex(v);
                    double x = p.x - 632117.25, y = p.y - 5712043.5;
                    p.z = Math.Round(ToeZ + 0.6 * Math.Sin(w[2] * x + 6 * w[0]) * Math.Cos(w[2] * y + 6 * w[1]) + 0.1 * r.NextDouble() - 0.05, 1);
                    d.Terrain.SetVertex(v, p);
                }
                d.LocalFrame = true;
                Built(d, "seed " + seed);
            }
        }

        // the third run's band is wider than the lowering, and the certificate and the bound of the catch lines count it
        [Fact]
        public void WideBand_IsCounted()
        {
            var d = Rising(0.05, true, v => v);
            int builds = 0;
            SlopeComposite.ThrowOnMixedBuildForTests = () => { ++builds; return false; };
            try { Built(d, "even slope"); } finally { SlopeComposite.ThrowOnMixedBuildForTests = null; }
            Assert.Equal(3, builds);
            foreach (var run in new[] { d.AutoCut, d.AutoFill }) {
                Assert.True(run.UsedToeBand >= 2 * run.UsedToeLowering, $"band {run.UsedToeBand:R} lowering {run.UsedToeLowering:R}");
                Assert.True(run.SnapBudget - run.budget_without_snap() >= 0.99 * run.UsedToeBand);
                Assert.True(run.CatchLineBandSlack >= run.UsedToeBand);
            }
        }

        [Fact]
        public void Reuse_GivesTheSame()
        {
            var d = Rising(0.05, true, Turned(60, 0));
            Built(d, "first");
            DMesh3 first = d.Composite;
            Built(d, "second");
            Assert.Equal("", Invariance.Difference(first, d.Composite));
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, 31), s.Translation);
            foreach (bool alongX in new[] { false, true }) {
                Func<Vector3d, Vector3d> own = Turned(60, 0);
                var r = Rising(0.05, alongX, own);
                var d = Rising(0.05, alongX, p => s.Apply(own(p)), length: s.Scale);
                Built(r, "reference"); Built(d, name);
                double cube = s.Scale * s.Scale * s.Scale;
                Assert.Equal(r.CutVolume, d.CutVolume / cube, 1e-3 * r.CutVolume);
                Assert.Equal(r.FillVolume, d.FillVolume / cube, 1e-3 * r.FillVolume);
                if (s.IsExact) Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
            }
        }
    }
}
