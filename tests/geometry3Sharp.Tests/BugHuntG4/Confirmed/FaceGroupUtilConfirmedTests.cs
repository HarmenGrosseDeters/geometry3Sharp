using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class FaceGroupUtilConfirmedTests
    {
        private static DMesh3 BuildSeparateTrianglesMesh(int count, int[] groups)
        {
            DMesh3 mesh = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: true);
            for (int i = 0; i < count; ++i)
            {
                double x = i * 3.0;
                int v0 = mesh.AppendVertex(new Vector3d(x, 0.0, 0.0));
                int v1 = mesh.AppendVertex(new Vector3d(x + 1.0, 0.0, 0.0));
                int v2 = mesh.AppendVertex(new Vector3d(x, 1.0, 0.0));
                int tid = mesh.AppendTriangle(v0, v1, v2, groups[i]);
                Assert.True(tid >= 0);
            }
            return mesh;
        }

        // mesh/FaceGroupUtil.cs: group_list_size() uses max live gid + 1 instead of covering mesh.MaxGroupID,
        // so querying counts[g] for a valid allocated group g < mesh.MaxGroupID whose triangles were reassigned
        // or removed throws IndexOutOfRangeException instead of returning 0.
        [Fact]
        public void CountAllGroups_QueryAllocatedButEmptiedGroup_ReturnsZero()
        {
            DMesh3 mesh = BuildSeparateTrianglesMesh(2, new int[] { 0, 5 });
            Assert.Equal(6, mesh.MaxGroupID);

            FaceGroupUtil.SetGroupToGroup(mesh, 5, 0);
            Assert.Equal(6, mesh.MaxGroupID);

            SparseList<int> counts = FaceGroupUtil.CountAllGroups(mesh);

            Assert.Equal(2, counts[0]);
            Assert.Equal(0, counts[5]);
        }
    }
}
