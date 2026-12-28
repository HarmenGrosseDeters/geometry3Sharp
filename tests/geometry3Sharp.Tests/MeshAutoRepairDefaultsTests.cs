using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshAutoRepair with nothing set runs the cleanup and says whether its result crosses itself (#3423) </summary>
    public class MeshAutoRepairDefaultsTests
    {
        [Fact]
        public void ANeedleOnASphereIsCollapsed()
        {
            DMesh3 m = NeedleMeshes.SphereWithBump(1e-4, 1e-7, out DMesh3 original, out int _);
            var repair = new MeshAutoRepair(new DMesh3(m));
            Assert.True(repair.Apply());
            var off = new MeshAutoRepair(new DMesh3(m)) { PostRepairCleanup = false };
            Assert.True(off.Apply());
            Assert.True(repair.Mesh.TriangleCount < off.Mesh.TriangleCount);
            Assert.False(repair.ResultSelfIntersects);
            Assert.Equal(NeedleMeshes.Volume(original), NeedleMeshes.Volume(repair.Mesh), 12);
            ResultChecks.AssertClean(repair.Mesh);
        }

        // the cleanup on by default took all but a few triangles of a mesh with one corner at infinity
        [Theory]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        [InlineData(double.NaN)]
        public void ACornerThatIsNotFiniteLeavesTheRest(double bad)
        {
            DMesh3 m = NeedleMeshes.SphereWithBump(1e-4, 1e-7, out DMesh3 _, out int _);
            m.SetVertex(m.VertexIndices().First(), new Vector3d(bad, 0, 0));
            var off = new MeshAutoRepair(new DMesh3(m)) { PostRepairCleanup = false };
            off.Apply();
            var repair = new MeshAutoRepair(m);
            repair.Apply();
            Assert.True(repair.Mesh.TriangleCount >= off.Mesh.TriangleCount - 8, repair.Mesh.TriangleCount + " of " + off.Mesh.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheSameInAnyFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = NeedleMeshes.SphereWithBump(1e-4, 1e-7, out DMesh3 _, out int _);
            m.RemoveTriangle(m.TriangleIndices().First());
            var here = new MeshAutoRepair(new DMesh3(m));
            var there = new MeshAutoRepair(Invariance.Transformed(m, s));
            Assert.True(here.Apply());
            Assert.True(there.Apply());
            Assert.Equal(here.ResultSelfIntersects, there.ResultSelfIntersects);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(here.Mesh, Invariance.MappedBack(there.Mesh, s)) ?? "");
            else {
                Assert.Equal(here.Mesh.TriangleCount, there.Mesh.TriangleCount);
                ResultChecks.AssertClean(there.Mesh);
            }
        }
    }
}
