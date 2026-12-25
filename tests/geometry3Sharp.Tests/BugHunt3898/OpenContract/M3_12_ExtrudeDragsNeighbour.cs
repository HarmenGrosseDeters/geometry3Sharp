using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M3_12_ExtrudeDragsNeighbour
    {
        // MeshExtrudeFaces step 1: "separate subset from neighbouring triangles". Two triangles share only vertex 0 and one is
        // extruded by 1 along y: the other one, which is not in the subset, stays where it is.
        [Fact]
        public void Extrude_LeavesATriangleThatTouchesAtAPoint()
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 1));
            m.AppendVertex(new Vector3d(-1, 0, 0)); m.AppendVertex(new Vector3d(-1, 0, -1));
            int inside = m.AppendTriangle(0, 1, 2), outside = m.AppendTriangle(0, 3, 4);
            Assert.True(new MeshExtrudeFaces(m, new[] { inside }).Extrude());
            Index3i tv = m.GetTriangle(outside);
            Assert.Equal(new[] { 0.0, 0.0, 0.0 }, new[] { tv.a, tv.b, tv.c }.Select(v => m.GetVertex(v).y));
        }
    }
}
