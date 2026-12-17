using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2641: RoundingRetryOrders / MeshRoundingRepair.OrderVariant. The option is off by default and then changes nothing; every order variant is a correct repair
    public class MeshRoundingRetryOrdersTests
    {
        static DMesh3 Cube(double h, double x0 = 0)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d(x0 + ((i & 1) == 0 ? -h : h), (i & 2) == 0 ? -h : h, (i & 4) == 0 ? -h : h));
            int[][] f = { new[]{0,2,1}, new[]{1,2,3}, new[]{4,5,6}, new[]{5,7,6}, new[]{0,1,4}, new[]{1,5,4}, new[]{2,6,3}, new[]{3,6,7}, new[]{0,4,2}, new[]{2,4,6}, new[]{1,3,5}, new[]{3,7,5} };
            foreach (var t in f) m.AppendTriangle(t[0], t[1], t[2]);
            return m;
        }

        [Fact]
        public void Defaults_AreOff()
        {
            Assert.Equal(0, new ExactMeshBoolean(new DMesh3(), new DMesh3(), ExactMeshBoolean.Operations.Union).RoundingRetryOrders);
            Assert.Equal(0, new MeshMiteredOffset().RepairRetryOrders);
            Assert.Equal(0, new MeshRoundingRepair(new DMesh3()).OrderVariant);
        }

        [Fact]
        public void RetryOption_DoesNotChangeASuccess()
        {
            // two overlapping cubes: the union is clean at once, so a retry never runs and the result is the same bit for bit
            var a = Cube(1.0); var b = Cube(1.0, 0.7);
            var off = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            var on = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true, RoundingRetryOrders = 3 };
            Assert.True(off.Compute()); Assert.True(on.Compute());
            Assert.Equal(off.Result.TriangleCount, on.Result.TriangleCount);
            foreach (int v in off.Result.VertexIndices()) Assert.Equal(off.Result.GetVertex(v), on.Result.GetVertex(v));
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void EveryVariant_IsACleanRepairOfASimpleDefect(int variant)
        {
            // a cube with one vertex pulled onto an edge neighbour (a degenerate triangle): every edit order removes it and leaves a closed clean solid
            var m = Cube(1.0);
            m.SetVertex(1, m.GetVertex(0) + new Vector3d(1e-14, 0, 0));
            var r = new MeshRoundingRepair(m) { OrderVariant = variant };
            r.Apply();
            Assert.True(r.IsClean);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
        }

        [Fact]
        public void Variants_AreDeterministic()
        {
            for (int variant = 1; variant <= 3; ++variant) {
                var results = new DMesh3[2];
                for (int k = 0; k < 2; ++k) {
                    var m = Cube(1.0);
                    m.SetVertex(1, m.GetVertex(0) + new Vector3d(1e-14, 0, 0));
                    new MeshRoundingRepair(m) { OrderVariant = variant }.Apply();
                    results[k] = m;
                }
                Assert.Equal(results[0].TriangleCount, results[1].TriangleCount);
                foreach (int v in results[0].VertexIndices()) Assert.Equal(results[0].GetVertex(v), results[1].GetVertex(v));
            }
        }
    }
}
