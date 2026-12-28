using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshAutoRepair.HoleFillCount / LargestHoleFillArea and MeshRobustRepair.HoleFillCount / LargestHoleFillShare (#4494): how much of a result closes holes </summary>
    public class MeshRobustRepairHoleFillReportTests
    {
        // a box without its top face (two triangles): one hole, a sixth of a cube's surface
        static DMesh3 OpenBox(Similarity s)
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriNormal(tid).z > 0.5)
                    m.RemoveTriangle(tid, true, false);
            }
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s.Apply(m.GetVertex(v)));
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OneHole_IsReportedWithItsShare(string name)
        {
            Similarity s = Similarity.ByName(name);
            var auto = new MeshAutoRepair(OpenBox(s));
            Assert.True(auto.Apply());
            Assert.Equal(1, auto.HoleFillCount);
            Assert.InRange(auto.LargestHoleFillArea / (s.ApplyLength(1) * s.ApplyLength(1)), 3.999, 4.001);

            var robust = new MeshRobustRepair(OpenBox(s));
            for (int run = 0; run < 2; ++run) {
                if (run == 1) robust.Mesh = OpenBox(s);
                Assert.True(robust.Apply(), robust.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.Repair, robust.ResultPath);
                Assert.Equal(1, robust.HoleFillCount);
                Assert.InRange(robust.LargestHoleFillShare, 0.1999, 0.2001);      // 4 of the 20 that the open box has
                Assert.Equal("", MeshRobustRepair.NotCleanReason(robust.Mesh));
            }
        }

        [Fact]
        public void ClosedInput_ReportsNoFill()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            var auto = new MeshAutoRepair(new DMesh3(m));
            Assert.True(auto.Apply());
            Assert.Equal(0, auto.HoleFillCount);
            Assert.Equal(0, auto.LargestHoleFillArea);
            var robust = new MeshRobustRepair(m);
            Assert.True(robust.Apply());
            Assert.Equal(0, robust.HoleFillCount);
            Assert.True(double.IsNaN(robust.LargestHoleFillShare) || robust.LargestHoleFillShare == 0);
        }
    }
}
