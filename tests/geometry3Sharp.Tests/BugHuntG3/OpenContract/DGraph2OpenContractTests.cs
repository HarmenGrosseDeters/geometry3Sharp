using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraph2OpenContractTests
    {
        [Fact]
        public void AppendVertex_WithExplicitColorWhenColorsDisabled_PreservesColor()
        {
            DGraph2 g = new DGraph2();
            Vector3f red = new Vector3f(1f, 0f, 0f);
            int v = g.AppendVertex(new Vector2d(0, 0), red);

            Assert.Equal(red, g.GetVertexColor(v));
        }

        [Fact]
        public void AppendPolygon_SingleVertexPolygon_DoesNotLeaveOrphanVertex()
        {
            DGraph2 g = new DGraph2();
            Polygon2d single = new Polygon2d();
            single.AppendVertex(new Vector2d(1, 2));

            g.AppendPolygon(single);

            Assert.Equal(0, g.VertexCount);
            Assert.Equal(0, g.EdgeCount);
        }

        [Fact]
        public void CopyConstructor_WithAllocatedUnusedEdgeGroups_PreservesMaxGroupId()
        {
            DGraph2 src = new DGraph2();
            src.AllocateEdgeGroup(); // 0
            src.AllocateEdgeGroup(); // 1
            src.AllocateEdgeGroup(); // 2 -> MaxGroupID == 3
            int v0 = src.AppendVertex(new Vector2d(0, 0));
            int v1 = src.AppendVertex(new Vector2d(1, 0));
            src.AppendEdge(v0, v1, 0);

            DGraph2 copy = new DGraph2(src);

            Assert.Equal(src.MaxGroupID, copy.MaxGroupID);
        }
    }
}
