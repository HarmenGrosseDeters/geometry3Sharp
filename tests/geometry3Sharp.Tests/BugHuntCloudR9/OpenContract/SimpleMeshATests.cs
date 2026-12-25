using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.SimpleMeshA
{
    [Trait("BugHunt", "OpenContract")]
    public class SimpleMeshATests
    {
        // a unit square in the XY plane, no triangles yet
        static SimpleMesh Square()
        {
            var m = new SimpleMesh();
            m.AppendVertex(0, 0, 0);
            m.AppendVertex(1, 0, 0);
            m.AppendVertex(1, 1, 0);
            m.AppendVertex(0, 1, 0);
            return m;
        }

        [Fact]
        public void CopyOfMesh_KeepsUngroupedTrianglesApart()
        {
            var mesh = new DMesh3();
            mesh.EnableTriangleGroups();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0)), b = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(1, 1, 0)), d = mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(a, b, c, 0);
            mesh.AppendTriangle(a, c, d);           // no group: -1
            Assert.Equal(-1, mesh.GetTriangleGroup(1));

            var copy = new SimpleMesh(mesh);
            Assert.Equal(0, copy.GetTriangleGroup(0));
            Assert.Equal(-1, copy.GetTriangleGroup(1));
        }

        // Documented is only that these throw for a mesh that is not a DMesh3, not in which state the mesh is left
        [Fact]
        public void RefusedMirror_LeavesMeshUnchanged()
        {
            var m = new SimpleMesh();
            m.AppendVertex(1, 2, 3);
            Assert.ThrowsAny<Exception>(() => MeshTransforms.Scale(m, new Vector3d(-1, 1, 1), Vector3d.Zero, true));
            Vector3d scaled = m.GetVertex(0);

            var f = new SimpleMesh();
            f.AppendVertex(1, 2, 3);
            Assert.ThrowsAny<Exception>(() => MeshTransforms.FlipLeftRightCoordSystems(f));
            Vector3d flipped = f.GetVertex(0);

            Assert.True(scaled.x == 1 && flipped.z == 3, "changed although refused: Scale x = " + scaled.x + ", Flip z = " + flipped.z);
        }
    }
}
