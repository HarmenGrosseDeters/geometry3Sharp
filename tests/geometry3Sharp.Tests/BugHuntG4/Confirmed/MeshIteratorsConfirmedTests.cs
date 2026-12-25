using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class MeshIteratorsConfirmedTests
    {
        [Fact]
        public void S01_InteriorVertices_MeshWithOnlyIsolatedVertices_YieldsEmpty()
        {
            // mesh/MeshIterators.cs:78-87 checks only !mesh.IsBoundaryVertex(i), which is true
            // for isolated vertices (0 incident edges/triangles) as well as surface interior vertices.
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 1, 0));

            Assert.Equal(3, mesh.VertexCount);
            Assert.Equal(0, mesh.TriangleCount);

            List<int> interior = MeshIterators.InteriorVertices(mesh).ToList();
            Assert.Empty(interior);
        }

        [Fact]
        public void S02_InteriorVertices_OpenMeshWithIsolatedVertexFromRemoveTriangle_ExcludesIsolatedVertex()
        {
            // Removing a triangle with bRemoveIsolatedVertices: false leaves v3 isolated (0 edges/triangles);
            // mesh/MeshIterators.cs:78-87 silently reports v3 as an interior vertex.
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(1, 1, 0));

            int t0 = mesh.AppendTriangle(v0, v1, v2);
            int t1 = mesh.AppendTriangle(v1, v3, v2);
            Assert.True(t0 >= 0 && t1 >= 0);

            MeshResult res = mesh.RemoveTriangle(t1, bRemoveIsolatedVertices: false);
            Assert.Equal(MeshResult.Ok, res);
            Assert.True(mesh.IsVertex(v3));
            Assert.Equal(0, mesh.GetVtxEdgeCount(v3));

            List<int> interior = MeshIterators.InteriorVertices(mesh).ToList();
            Assert.Empty(interior);
        }

        [Fact]
        public void S03_GroupBoundaryVertices_BowtieWithIntMinValueAndAnotherGroup_IncludesVertex()
        {
            // mesh/MeshIterators.cs:91-100 delegates to DMesh3.IsGroupBoundaryVertex (mesh/DMesh3.cs:2127-2151),
            // which initializes group_id = int.MinValue as a sentinel and silently misses v0 when the first fan
            // has group int.MinValue and the second fan has group 1.
            DMesh3 mesh = new DMesh3(MeshComponents.FaceGroups);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(-1, 0, 0));
            int v4 = mesh.AppendVertex(new Vector3d(0, -1, 0));

            int t0 = mesh.AppendTriangle(v0, v1, v2, int.MinValue);
            int t1 = mesh.AppendTriangle(v0, v3, v4, 1);
            Assert.True(t0 >= 0 && t1 >= 0);
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));

            List<int> groupBoundaryVerts = MeshIterators.GroupBoundaryVertices(mesh).ToList();
            Assert.Equal(new List<int> { v0 }, groupBoundaryVerts);
        }

        [Fact]
        public void S04_GroupJunctionVertices_ClosedTetrahedronWithIntMaxValueGroup_IncludesJunctionVertices()
        {
            // mesh/MeshIterators.cs:103-112 delegates to DMesh3.IsGroupJunctionVertex (mesh/DMesh3.cs:2158-2182),
            // which initializes groups = Index2i.Max ((int.MaxValue, int.MaxValue)) as sentinels and silently
            // ignores group int.MaxValue on a closed manifold tetrahedron.
            DMesh3 mesh = new DMesh3(MeshComponents.FaceGroups);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 0, 1));

            // v0 touches groups {int.MaxValue, 0, 1}; v1 touches {int.MaxValue, 1, 0}
            // v2 touches {int.MaxValue, 0}; v3 touches {0, 1}
            int t0 = mesh.AppendTriangle(v0, v1, v2, int.MaxValue);
            int t1 = mesh.AppendTriangle(v0, v2, v3, 0);
            int t2 = mesh.AppendTriangle(v0, v3, v1, 1);
            int t3 = mesh.AppendTriangle(v1, v3, v2, 0);
            Assert.True(t0 >= 0 && t1 >= 0 && t2 >= 0 && t3 >= 0);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));

            List<int> junctionVerts = MeshIterators.GroupJunctionVertices(mesh).ToList();
            Assert.Equal(new List<int> { v0, v1 }, junctionVerts);
        }
    }
}
