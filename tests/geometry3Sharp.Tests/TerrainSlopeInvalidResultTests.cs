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
