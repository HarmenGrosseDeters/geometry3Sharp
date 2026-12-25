using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3896: a composite that is not a valid mesh is a failure, not a result
    public class TerrainSlopeInvalidResultTests
    {
        static TerrainSlopeDesign Design(SlopeToe.Sides side, double toeZ, double terrainZ, double angle, bool local, double[] xy)
        {
            var terrain = new DMesh3();
            const int n = 33; double c = Math.Cos(angle), s = Math.Sin(angle);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double x = i - 16, y = j - 16;
                    terrain.AppendVertex(new Vector3d(512345.678 + (x * c - y * s), 5712345.123 + (x * s + y * c), terrainZ));
                }
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int k = j * n + i; terrain.AppendTriangle(k, k + 1, k + n + 1); terrain.AppendTriangle(k, k + n + 1, k + n); }
            var toe = Enumerable.Range(0, xy.Length / 2).Select(i => new Vector3d(xy[2 * i], xy[2 * i + 1], toeZ)).ToList();
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.02, BuildComposite = true, Direction = TerrainSlopeDesign.Directions.Fill, LocalFrame = local };
            d.Toes.Add(SlopeToe.Constant(toe, false, side, SlopeSpec.Ratio(1.5)));
            d.Compute();
            return d;
        }

        public static TheoryData<int> Cases = new TheoryData<int> { 0, 1, 2 };

        static TerrainSlopeDesign Case(int i, bool local)
        {
            if (i == 0)
                return Design(SlopeToe.Sides.Right, -0.14819535349877336, -2.3038964839204663, 0, local, new double[] { 512349.53500000003, 5712349.123, 512349.53500000003, 5712344.691000001, 512349.31200000003, 5712341.786, 512349.16000000003, 5712347.839, 512342.863, 5712343.998, 512341.821, 5712347.191000001, 512341.821, 5712349.123 });
            if (i == 1)
                return Design(SlopeToe.Sides.Left, 0.02458077903118952, -1.0666180101067844, 2.262851716766784, local, new double[] { 512344.728, 5712349.34, 512343.837, 5712344.065, 512346.988, 5712343.04, 512347.96, 5712348.794 });
            return Design(SlopeToe.Sides.Left, -0.1944497242544078, -1.7296040501117729, 0.8557940703162561, local, new double[] { 512345.248, 5712339.673, 512346.879, 5712341.169, 512345.039, 5712340.9180000005, 512344.493, 5712341.782, 512343.188, 5712347.8950000005, 512340.212, 5712345.165 });
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void BowtieAwayFromTheToe_IsCompositeFailed(int i)
        {
            var d = Case(i, false);
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.CompositeFailed, d.Status + " " + d.Message);
            Assert.Contains("bowtie", d.Message);
            Assert.Contains("LocalFrame", d.Message);
            Assert.Null(d.Composite);
            Assert.NotNull(d.SlopeSurface);
            Assert.False(d.IsComplete);
        }

        // a bowtie that the given terrain has is not the design's
        [Fact]
        public void TerrainWithABowtie_IsBuilt()
        {
            var terrain = new DMesh3();
            const int n = 21;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    terrain.AppendVertex(new Vector3d(i, j, 2));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int k = j * n + i; terrain.AppendTriangle(k, k + 1, k + n + 1); terrain.AppendTriangle(k, k + n + 1, k + n); }
            int a = terrain.AppendVertex(new Vector3d(21, 20, 2)), b = terrain.AppendVertex(new Vector3d(21, 21, 2));
            terrain.AppendTriangle(n * n - 1, a, b);
            Assert.True(terrain.IsBowtieVertex(n * n - 1));
            var toe = new List<Vector3d> { new Vector3d(6, 6, 0), new Vector3d(10, 6, 0), new Vector3d(10, 10, 0), new Vector3d(6, 10, 0) };
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, Direction = TerrainSlopeDesign.Directions.Cut };
            d.Toes.Add(SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1)));
            d.Compute();
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Status + " " + d.Message);
            Assert.Contains(d.Composite.VertexIndices(), v => d.Composite.IsBowtieVertex(v));
        }

        // a bench or a bank on ground with whole-number heights, where the ground often only touches the slope
        static TerrainSlopeDesign OnGrid(int seed, bool utm, TerrainSlopeDesign.CompositeKinds kind)
        {
            var r = new Random(seed);
            int n = 17 + r.Next(8), c = n / 2;
            double w = r.Next(1, 4), h = r.Next(1, 4), ratio = r.Next(1, 3);
            double x0 = utm ? 500000 : 0, y0 = utm ? 5700000 : 0, cx = x0 + c, cy = y0 + c;
            bool closed = r.Next(2) == 0;
            var dir = new[] { TerrainSlopeDesign.Directions.Cut, TerrainSlopeDesign.Directions.Fill, TerrainSlopeDesign.Directions.Auto }[r.Next(3)];
            var terrain = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) terrain.AppendVertex(new Vector3d(x0 + i, y0 + j, r.Next(0, 6)));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int k = j * n + i;
                    if (((i + j) & 1) == 0) { terrain.AppendTriangle(k, k + 1, k + n + 1); terrain.AppendTriangle(k, k + n + 1, k + n); }
                    else { terrain.AppendTriangle(k, k + 1, k + n); terrain.AppendTriangle(k + 1, k + n + 1, k + n); }
                }
            var toe = new List<Vector3d> { new Vector3d(cx - w, cy - h, 0), new Vector3d(cx + w, cy - h, 0) };
            if (closed) { toe.Add(new Vector3d(cx + w, cy + h, 0)); toe.Add(new Vector3d(cx - w, cy + h, 0)); }
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, CompositeKind = kind, Direction = dir };
            d.Toes.Add(SlopeToe.Constant(toe, closed, closed ? SlopeToe.Sides.Outside : SlopeToe.Sides.Left, SlopeSpec.Ratio(ratio)));
            d.Compute();
            return d;
        }

        public static TheoryData<int, bool, TerrainSlopeDesign.Statuses> GridCases = new TheoryData<int, bool, TerrainSlopeDesign.Statuses> {
            { 1019, false, TerrainSlopeDesign.Statuses.Success }, { 102, false, TerrainSlopeDesign.Statuses.Success },                  // Replacement touches itself
            { 1019, true, TerrainSlopeDesign.Statuses.Success }, { 102, true, TerrainSlopeDesign.Statuses.Success },                    // SlopeRegion touches itself
            { 1132, false, TerrainSlopeDesign.Statuses.NoDaylight }, { 1195, false, TerrainSlopeDesign.Statuses.NoDaylight },           // a run of Auto has no daylight
            { 2118, false, TerrainSlopeDesign.Statuses.CompositeFailed }, { 2019, false, TerrainSlopeDesign.Statuses.CompositeFailed }  // a bowtie in the terrain with the slope
        };

        // the kinds are the same terrain, so they have the same status: a Replacement (or SlopeRegion) that touches itself in a
        // point is not a defect where the terrain closes it, and a run of Auto that has no daylight is said
        [Theory]
        [MemberData(nameof(GridCases))]
        public void PartThatTouchesItself_IsJudgedInTheTerrain(int seed, bool utm, TerrainSlopeDesign.Statuses expected)
        {
            foreach (var kind in new[] { TerrainSlopeDesign.CompositeKinds.Full, TerrainSlopeDesign.CompositeKinds.Replacement }) {
                var d = OnGrid(seed, utm, kind);
                Assert.True(d.Status == expected, kind + " " + d.Status + " " + d.Message);
                if (expected == TerrainSlopeDesign.Statuses.CompositeFailed) Assert.Contains("bowtie", d.Message);
                else Assert.NotNull(kind == TerrainSlopeDesign.CompositeKinds.Full ? d.Composite : d.Replacement);
                // (the runs of Auto are not checked themselves: a failure there would hide that a run has no daylight)
                if (d.AutoCut != null) Assert.DoesNotContain("bowtie", d.AutoCut.Message + d.AutoFill.Message);
            }
        }

        // two cells without data that touch in a corner (a grid with gaps): the terrain has a bowtie vertex there, and the cut lowers it.
        // It is still the terrain's, so the design says that it has no daylight and keeps its meshes
        [Theory]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Full, false)]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Replacement, false)]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Full, true)]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Replacement, true)]
        public void BowtieOfTheTerrainLoweredByTheCut_IsNotTheDesigns(TerrainSlopeDesign.CompositeKinds kind, bool local)
        {
            const int n = 13;
            var terrain = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) terrain.AppendVertex(new Vector3d(i, j, 3));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    if ((i == 5 && j == 6) || (i == 6 && j == 7)) continue;
                    int k = j * n + i;
                    terrain.AppendTriangle(k, k + 1, k + n + 1); terrain.AppendTriangle(k, k + n + 1, k + n);
                }
            Assert.True(terrain.IsBowtieVertex(7 * n + 6));
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, CompositeKind = kind, Direction = TerrainSlopeDesign.Directions.Cut, LocalFrame = local };
            d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { new Vector3d(3.5, 5.5, 0), new Vector3d(8.5, 5.5, 0) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
            d.Compute();
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.NoDaylight, d.Status + " " + d.Message);
            Assert.NotNull(kind == TerrainSlopeDesign.CompositeKinds.Full ? d.Composite : d.Replacement);
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void WithLocalFrame_IsValid(int i)
        {
            var d = Case(i, true);
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Status + " " + d.Message);
            Assert.True(d.Composite.CheckValidity(false, FailMode.ReturnOnly));
        }
    }
}
