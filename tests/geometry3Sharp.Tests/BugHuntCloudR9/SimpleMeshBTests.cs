using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.SimpleMeshB
{
    public class SimpleMeshBTests
    {
        static readonly double[] QuadXyz = { 0, 0, 0,  2, 0, 0,  2, 3, 0,  0, 3, 0 };

        // tetrahedron, 4 vertices, 4 triangles, no groups
        static DMesh3 Tetra()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(0, 2, 0));
            m.AppendVertex(new Vector3d(0, 0, 3));
            m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(0, 1, 3);
            m.AppendTriangle(0, 3, 2);
            m.AppendTriangle(1, 2, 3);
            return m;
        }

        // the group check compares lengths after the triangles were added, so the given groups are dropped
        [Fact]
        public void AppendTriangles_IndexArray_KeepsGivenGroups()
        {
            var m = new SimpleMesh();
            m.AppendVertices(new VectorArray3d(QuadXyz));
            m.AppendTriangles(new IndexArray3i(new int[] { 0, 1, 2, 0, 2, 3 }), new int[] { 7, 9 });
            Assert.Equal(2, m.TriangleCount);
            Assert.True(m.HasTriangleGroups);
            Assert.Equal(7, m.GetTriangleGroup(0));
            Assert.Equal(9, m.GetTriangleGroup(1));
        }

        // MeshEditor.AppendMesh asks GetTriangleGroup of a mesh without groups: DMesh3 answers -1, SimpleMesh throws
        [Fact]
        public void Combine_SimpleMeshesWithoutGroups()
        {
            var s = new SimpleMesh(Tetra());
            Assert.False(s.HasTriangleGroups);
            DMesh3 both = null;
            Exception e = Record.Exception(() => { both = MeshEditor.Combine(s, s); });
            Assert.Null(e);
            Assert.Equal(8, both.VertexCount);
            Assert.Equal(8, both.TriangleCount);
        }

        // Initialize replaces the whole mesh but leaves the timestamp
        [Fact]
        public void Initialize_ChangesTimestamp()
        {
            var m = new SimpleMesh();
            m.AppendVertex(1, 2, 3);
            int before = m.Timestamp;
            m.Initialize(new VectorArray3d(QuadXyz), new VectorArray3i(new int[] { 0, 1, 2, 0, 2, 3 }));
            Assert.Equal(4, m.VertexCount);
            Assert.NotEqual(before, m.Timestamp);
            before = m.Timestamp;
            m.Initialize();
            Assert.Equal(0, m.VertexCount);
            Assert.NotEqual(before, m.Timestamp);
        }

        // DMesh3.InvalidID (-1) is no vertex and no triangle
        [Fact]
        public void InvalidID_IsNoVertexAndNoTriangle()
        {
            var s = new SimpleMesh(Tetra());
            Assert.True(s.IsVertex(3));
            Assert.False(s.IsVertex(4));
            Assert.False(s.IsVertex(DMesh3.InvalidID));
            Assert.False(s.IsTriangle(DMesh3.InvalidID));
        }

        // a copy of a mesh with "no group" (-1) next to group 0 merges the two
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void Copy_KeepsGroupMinusOne()
        {
            var d = new DMesh3(false, false, false, true);
            foreach (double x in new double[] { 0, 2, 2 })
                d.AppendVertex(new Vector3d(x, d.VertexCount, 0));
            d.AppendVertex(new Vector3d(-5, 4, 0));
            d.AppendTriangle(0, 1, 2);          // group -1
            d.AppendTriangle(0, 2, 3, 0);
            Assert.Equal(-1, d.GetTriangleGroup(0));
            var s = new SimpleMesh(d);
            Assert.Equal(0, s.GetTriangleGroup(1));
            Assert.Equal(-1, s.GetTriangleGroup(0));
        }
    }
}
