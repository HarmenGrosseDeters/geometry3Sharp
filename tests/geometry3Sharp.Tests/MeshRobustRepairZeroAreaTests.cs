using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair on inputs whose triangles all have zero area: MeasureFilledSpace shot a ray along the normal such a triangle does not have, and Apply() threw (#3821)
    /// </summary>
    public class MeshRobustRepairZeroAreaTests
    {
        static DMesh3 Mesh(string kind)
        {
            var m = new DMesh3();
            for (int i = 0; i < 4; ++i)
                m.AppendVertex(new Vector3d(i, 0, 0));
            m.AppendTriangle(0, 1, 2);
            if (kind == "two triangles")
                m.AppendTriangle(1, 3, 2);
            if (kind == "closed") {
                m.AppendTriangle(0, 3, 1);
                m.AppendTriangle(1, 3, 2);
                m.AppendTriangle(2, 3, 0);
            }
            return m;
        }

        [Theory]
        [InlineData("one triangle")]
        [InlineData("two triangles")]
        [InlineData("closed")]
        public void ZeroAreaInput_MeasureFilledSpace_DoesNotThrow(string kind)
        {
            var repair = new MeshRobustRepair(Mesh(kind)) { MeasureFilledSpace = true };
            bool ok = repair.Apply();
            var plain = new MeshRobustRepair(Mesh(kind));
            Assert.Equal(plain.Apply(), ok);
            Assert.Equal(plain.ResultPath, repair.ResultPath);
            Assert.True(ok);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.Equal(0, repair.FilledSpaceShare);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ZeroAreaInput_Moved_DoesNotThrow(string similarity)
        {
            var repair = new MeshRobustRepair(Invariance.Transformed(Mesh("closed"), Similarity.ByName(similarity))) { MeasureFilledSpace = true };
            repair.Apply();
            double share = repair.FilledSpaceShare;
            Assert.True(double.IsNaN(share) || (share >= 0 && share <= 1), share.ToString());
        }
    }
}
