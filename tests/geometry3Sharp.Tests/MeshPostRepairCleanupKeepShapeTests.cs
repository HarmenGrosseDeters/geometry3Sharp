using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The cleanup of MeshAutoRepair adds no crossing and keeps thin parts (#3423): without KeepShape it took a clean plate 0.0001 thick to one that crosses
    /// itself, and a needle collapse in a row moved a surface or took a fifth of a thin pin's volume.
    /// </summary>
    public class MeshPostRepairCleanupKeepShapeTests
    {
        static DMesh3 Slab(double x, double y, double z)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * new Vector3d(x, y, z)), EdgeVertices = 9 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        static DMesh3 Repaired(DMesh3 m)
        {
            var repair = new MeshAutoRepair(new DMesh3(m)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            return repair.Mesh;
        }

        [Theory]
        [InlineData(12, 1e-4, 6)]
        [InlineData(12, 2e-3, 6)]
        [InlineData(1e-5, 1, 1e-5)]
        public void AThinPartKeepsItsShape(double x, double y, double z)
        {
            DMesh3 before = Repaired(Slab(x, y, z));
            var cleaned = new DMesh3(before);
            new MeshPostRepairCleanup(cleaned).Apply();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(cleaned));
            Assert.True(cleaned.IsClosed());
            double volume = Invariance.Volume(before);
            Assert.InRange(Invariance.Volume(cleaned), volume * (1 - 1.001e-4), volume * (1 + 1.001e-4));
        }

        [Fact]
        public void WithoutKeepShapeAThinPlateCrossesItself()
        {
            DMesh3 m = Repaired(Slab(12, 1e-4, 6));
            new MeshPostRepairCleanup(m) { KeepShape = false }.Apply();
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AThinPlateInAnyFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Repaired(Slab(12, 1e-4, 6));
            var here = new DMesh3(m);
            DMesh3 there = Invariance.Transformed(m, s);
            new MeshPostRepairCleanup(here).Apply();
            new MeshPostRepairCleanup(there).Apply();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(there));
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(here, Invariance.MappedBack(there, s)));
        }
    }
}
