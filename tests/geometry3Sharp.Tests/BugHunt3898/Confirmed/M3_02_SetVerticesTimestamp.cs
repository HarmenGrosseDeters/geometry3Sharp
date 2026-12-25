using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_02_SetVerticesTimestamp
    {
        // DMesh3.ShapeTimestamp: "incremented any time any vertex position is changed". DMeshAABBTree3: "if the mesh is
        // modified afterwards (any vertex position ...) queries throw an Exception until Build() is called again".
        // Here the mesh moves 10 along x, so a tree built before must not be valid any more.
        [Fact]
        public void Apply_OutdatesASpatialTreeOfTheMesh()
        {
            DMesh3 m = BugHuntMeshes.Box(3);
            var tree = new DMeshAABBTree3(m, true);
            var moved = new DMesh3(m);
            MeshTransforms.Translate(moved, 10, 0, 0);
            var change = new SetVerticesMeshChange {
                OldPositions = new DVector<double>(m.VerticesBuffer), NewPositions = new DVector<double>(moved.VerticesBuffer)
            };
            int stamp = m.ShapeTimestamp;
            change.Apply(m);
            Assert.True(m.GetBounds().Min.x > 8, "the vertices did move");
            Assert.True(m.ShapeTimestamp > stamp, "ShapeTimestamp did not change");
            Assert.False(tree.IsValid);
        }
    }
}
