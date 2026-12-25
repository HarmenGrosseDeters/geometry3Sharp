using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class MeshIteratorsOpenContractTests
    {
        [Fact]
        public void S05_GroupJunctionVertices_TwoGroupCheckerboardWithFourGroupBoundaryEdges_IncludesCenterVertex()
        {
            // mesh/MeshIterators.cs:103-112 delegates to DMesh3.IsGroupJunctionVertex (mesh/DMesh3.cs:2155-2182),
            // whose XML doc states "returns true if more than two group boundary edges meet at vertex
            // (ie 3+ groups meet at this vertex)". On a 2-group checkerboard fan (groups 0, 1, 0, 1),
            // 4 group boundary edges meet at v0, yet GroupJunctionVertices silently omits v0.
            DMesh3 mesh = new DMesh3(MeshComponents.FaceGroups);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(-1, 0, 0));
            int v4 = mesh.AppendVertex(new Vector3d(0, -1, 0));

            mesh.AppendTriangle(v0, v1, v2, 0);
            mesh.AppendTriangle(v0, v2, v3, 1);
            mesh.AppendTriangle(v0, v3, v4, 0);
            mesh.AppendTriangle(v0, v4, v1, 1);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));

            List<int> groupBoundaryEdges = MeshIterators.GroupBoundaryEdges(mesh).ToList();
            Assert.Equal(4, groupBoundaryEdges.Count);

            List<int> junctionVerts = MeshIterators.GroupJunctionVertices(mesh).ToList();
            Assert.Contains(v0, junctionVerts);
        }
    }
}
