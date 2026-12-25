using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_RemoveOccludedTriangles_Tests
    {
        [Fact]
        public void Apply_CalledTwiceWithPrebuiltSpatial_SecondCallSucceedsWithNoMoreRemovals()
        {
            DMesh3 outer = new TrivialBox3Generator()
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 5.0, 5.0))
            }.Generate().MakeDMesh();
            DMesh3 inner = new TrivialBox3Generator()
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();

            MeshEditor.Append(outer, inner);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(outer, true);

            RemoveOccludedTriangles op = new RemoveOccludedTriangles(outer, spatial);
            op.InsideMode = RemoveOccludedTriangles.CalculationMode.AnalyticWindingNumber;

            Assert.True(op.Apply());
            Assert.Equal(12, op.RemovedT.Count);
            Assert.Equal(12, outer.TriangleCount);
            Assert.True(outer.IsClosed());

            Assert.True(op.Apply());
            Assert.Empty(op.RemovedT);
            Assert.Equal(12, outer.TriangleCount);
            Assert.True(outer.IsClosed());
        }
    }
}
