using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainSlopeScaleTests
    {
        // issue 3879: open toes with three points on flat terrain at z = 91. The lateral limit at a toe end split the
        // map's faces by a line through a point at distance 1 from the end, so scaling changed which faces were split.
        static string Design(double[] p, SlopeToe.Sides side, TerrainSlopeDesign.Directions direction, double ratio, double c)
        {
            const int n = 25;
            var terrain = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) terrain.AppendVertex(new Vector3d(i, j, 91) * c);
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int a = j * n + i; terrain.AppendTriangle(a, a + 1, a + n + 1); terrain.AppendTriangle(a, a + n + 1, a + n); }
            var toe = Enumerable.Range(0, 3).Select(i => new Vector3d(p[2 * i], p[2 * i + 1], 90) * c).ToList();
            var d = new TerrainSlopeDesign() {
                Toes = { SlopeToe.Constant(toe, false, side, SlopeSpec.Ratio(ratio)) },
                Terrain = terrain, Direction = direction, Tolerance = 0.05 * c, BuildComposite = true
            };
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            var sb = new System.Text.StringBuilder();
            foreach (DMesh3 m in new[] { d.SlopeSurface, d.Composite }) {
                Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
                sb.Append($"[{m.VertexCount} {m.TriangleCount}]");
                foreach (string v in m.VertexIndices().Select(i => m.GetVertex(i) / c)
                             .Select(q => FormattableString.Invariant($" {q.x:R},{q.y:R},{q.z:R}")).OrderBy(x => x, StringComparer.Ordinal))
                    sb.Append(v);
            }
            return sb.ToString();
        }

        [Theory]
        [InlineData(new double[] { 17, 13, 19, 17, 13, 11 }, SlopeToe.Sides.Right, TerrainSlopeDesign.Directions.Cut, 1.0)]
        [InlineData(new double[] { 8, 14, 8, 19, 9, 15 }, SlopeToe.Sides.Left, TerrainSlopeDesign.Directions.Cut, 0.5)]
        [InlineData(new double[] { 18, 9, 6, 12, 17, 10 }, SlopeToe.Sides.Left, TerrainSlopeDesign.Directions.Auto, 2.0)]
        [InlineData(new double[] { 8, 18, 17, 12, 15, 18 }, SlopeToe.Sides.Right, TerrainSlopeDesign.Directions.Fill, 2.0)]
        [InlineData(new double[] { 16, 19, 11, 10, 10, 15 }, SlopeToe.Sides.Left, TerrainSlopeDesign.Directions.Cut, 0.5)]
        public void ScalingByPowersOfTwo_GivesTheSameMesh(double[] toe, SlopeToe.Sides side, TerrainSlopeDesign.Directions direction, double ratio)
        {
            string at1 = Design(toe, side, direction, ratio, 1);
            var scales = Similarity.All().Where(s => s.IsExact).Select(s => s.Scale).Concat(new[] { 0.5, 2.0 });
            foreach (double c in scales)
                Assert.True(at1 == Design(toe, side, direction, ratio, c), "another mesh at scale " + c);
        }

        // far outside the usual sizes: at 2^25 the crossing of the two lateral limits was found with a point at distance 1,
        // at 2^60 the side of the slope too
        [Theory]
        [InlineData(new double[] { 15, 17, 16, 13, 8, 13 })]
        [InlineData(new double[] { 18, 7, 10, 8, 17, 13 })]
        public void ScalingByLargePowersOfTwo_GivesTheSameMesh(double[] toe)
        {
            string at1 = Design(toe, SlopeToe.Sides.Right, TerrainSlopeDesign.Directions.Cut, 1, 1);
            foreach (int k in new[] { -40, 25, 40, 60 })
                Assert.True(at1 == Design(toe, SlopeToe.Sides.Right, TerrainSlopeDesign.Directions.Cut, 1, Math.Pow(2, k)), "another mesh at scale 2^" + k);
        }
    }
}
