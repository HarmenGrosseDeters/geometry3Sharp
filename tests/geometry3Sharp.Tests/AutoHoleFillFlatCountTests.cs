using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4683: a mesh that has a degenerate triangle already gets a crack closed by a flat triangle with true (#3789: refusing would
    // leave the hole open and the mesh no cleaner); FlatTriangleCount names it
    public class AutoHoleFillFlatCountTests
    {
        // a tetrahedron whose edge 0-1 has a third vertex (4) on it, used by one face only: a crack of the vertices 0, 4, 1.
        // With unrelatedFlat, a flat triangle far away
        static DMesh3 Crack(bool unrelatedFlat)
        {
            var m = new DMesh3(false);
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 2, 0), new Vector3d(1, 1, 2), new Vector3d(1, 0, 0) })
                m.AppendVertex(p);
            foreach (var t in new[] { new Index3i(0, 2, 4), new Index3i(4, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(2, 0, 3) })
                Assert.True(m.AppendTriangle(t) >= 0);
            if (unrelatedFlat) {
                int a = m.AppendVertex(new Vector3d(5, 0, 0)), b = m.AppendVertex(new Vector3d(6, 0, 0)), c = m.AppendVertex(new Vector3d(7, 0, 0));
                Assert.True(m.AppendTriangle(a, b, c) >= 0);
            }
            return m;
        }

        static EdgeLoop CrackLoop(DMesh3 m) => new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(4));

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_FlatFillOfACrackIsNamed(string frame)
        {
            DMesh3 m = Invariance.Transformed(Crack(true), Similarity.ByName(frame));
            var fill = new AutoHoleFill(m, CrackLoop(m));
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(1, fill.FlatTriangleCount);
            int t = Assert.Single(fill.FillTriangles);
            Assert.Equal(new[] { 0, 1, 4 }, m.GetTriangle(t).array.OrderBy(v => v));

            // a second Apply() of the same instance, on the now closed crack, keeps nothing of the first
            Assert.False(fill.Apply());
            Assert.Equal(0, fill.FlatTriangleCount);
            Assert.Empty(fill.FillTriangles);
        }

        [Fact]
        public void CleanMeshRefusesTheCrack()
        {
            DMesh3 m = Crack(false);
            var fill = new AutoHoleFill(m, CrackLoop(m));
            Assert.False(fill.Apply());
            Assert.Equal(0, fill.FlatTriangleCount);
            Assert.Empty(fill.FillTriangles);
            Assert.Equal(5, m.TriangleCount);
        }

        // flat is judged by the triangle's own shape, degenerate by NotCleanReason by its area in the model: a very narrow slit of a
        // clean mesh is filled, counted, and passes NotCleanReason
        [Fact]
        public void NarrowSlitOfACleanMeshIsCountedAndPasses()
        {
            DMesh3 m = Crack(false);
            m.SetVertex(4, new Vector3d(1, 1e-8, 0));
            var fill = new AutoHoleFill(m, CrackLoop(m));
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(1, fill.FlatTriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply());
            Assert.Equal(6, m.TriangleCount);
        }

        // what the docs advise where flat triangles must not remain
        [Fact]
        public void RobustRepairRemovesTheNamedTriangle()
        {
            DMesh3 m = Crack(false);
            Assert.True(m.AppendTriangle(0, 4, 1) >= 0);     // (the fill of the test above)
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }
    }
}
