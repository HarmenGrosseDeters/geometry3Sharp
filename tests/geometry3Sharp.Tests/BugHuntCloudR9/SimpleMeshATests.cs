using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.SimpleMeshA
{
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
        public void AppendTriangles_IndexArray_KeepsGroups()
        {
            SimpleMesh m = Square();
            m.AppendTriangles(new IndexArray3i(new int[] { 0, 1, 2, 0, 2, 3 }), new int[] { 7, 9 });
            Assert.Equal(2, m.TriangleCount);
            Assert.True(m.HasTriangleGroups, "the groups given to AppendTriangles are lost");
            Assert.Equal(new int[] { 7, 9 }, m.GetFaceGroupsArray());
        }

        [Fact]
        public void IsVertex_IsTriangle_InvalidID_IsFalse()
        {
            SimpleMesh m = Square();
            m.AppendTriangle(0, 1, 2);
            // DMesh3 answers false for the same ids
            Assert.False(m.IsVertex(DMesh3.InvalidID), "IsVertex(-1)");
            Assert.False(m.IsTriangle(DMesh3.InvalidID), "IsTriangle(-1)");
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

        [Fact]
        public void Initialize_ChangesTimestamp()
        {
            SimpleMesh m = Square();
            int before = m.Timestamp;
            m.Initialize(new VectorArray3d(new double[] { 5, 0, 0, 6, 0, 0, 5, 1, 0 }), new VectorArray3i(new int[] { 0, 1, 2 }));
            Assert.Equal(3, m.VertexCount);         // the mesh is another one
            bool arrays = m.Timestamp != before;

            before = m.Timestamp;
            m.Initialize(true, true, true, true);
            Assert.Equal(0, m.VertexCount);
            bool flags = m.Timestamp != before;
            Assert.True(arrays && flags, "timestamp changed: Initialize(arrays) " + arrays + ", Initialize(flags) " + flags);
        }

        // Documented is only that these throw for a mesh that is not a DMesh3, not in which state the mesh is left
        [Fact]
        [Trait("Kind", "OpenContract")]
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
