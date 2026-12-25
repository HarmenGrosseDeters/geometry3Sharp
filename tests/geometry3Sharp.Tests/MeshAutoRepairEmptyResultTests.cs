using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAutoRepair.Apply() removes triangles without a neighbour. Where that leaves nothing, it returned true (#3832)
    /// </summary>
    public class MeshAutoRepairEmptyResultTests
    {
        static DMesh3 Separate(int n)
        {
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) {
                int a = m.AppendVertex(new Vector3d(3 * i, 0, 0));
                int b = m.AppendVertex(new Vector3d(3 * i + 1, 0, 0));
                int c = m.AppendVertex(new Vector3d(3 * i, 1, 0));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(100)]
        public void EveryTriangleRemoved_IsNoSuccess(int n)
        {
            var repair = new MeshAutoRepair(Separate(n));
            Assert.False(repair.Apply());
            Assert.Equal(0, repair.Mesh.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EveryTriangleRemoved_Moved_IsNoSuccess(string similarity)
        {
            var repair = new MeshAutoRepair(Invariance.Transformed(Separate(3), Similarity.ByName(similarity)));
            Assert.False(repair.Apply());
            Assert.Equal(0, repair.Mesh.TriangleCount);
        }

        [Fact]
        public void EmptyInput_And_SomethingLeft_AreSuccess()
        {
            Assert.True(new MeshAutoRepair(new DMesh3()).Apply());
            DMesh3 boxAndLoose = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 10), Vector3d.One) }.Generate().MakeDMesh();
            MeshEditor.Append(boxAndLoose, Separate(1));
            var repair = new MeshAutoRepair(boxAndLoose);
            Assert.True(repair.Apply());
            Assert.Equal(12, repair.Mesh.TriangleCount);
        }
    }
}
