using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Confirmed.SimpleMeshB
{
    [Trait("BugHunt", "Confirmed")]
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
    }
}
