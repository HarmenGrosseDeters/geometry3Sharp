using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Resolve(mesh, out run) tells why there is no result, or which defects are left in it </summary>
    public class ExactMeshBooleanResolveRunTests
    {
        static DMesh3 Box()
        {
            return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CleanResult_IsMarkedClean(string similarity)
        {
            DMesh3 m = Invariance.Transformed(Box(), Similarity.ByName(similarity));
            DMesh3 result = ExactMeshBoolean.Resolve(m, out ExactMeshBoolean run);
            Assert.True(run.RoundingClean, run.Error);
            Assert.Equal(12, result.TriangleCount);
        }

        [Fact]
        public void DefectsLeft_AreNamed_AndTheResultIsThatOfResolve()
        {
            DMesh3 m = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.FoldedCluster, 36, 1);
            DMesh3 result = ExactMeshBoolean.Resolve(m, out ExactMeshBoolean run);
            Assert.False(run.RoundingClean);
            Assert.NotEqual("", run.Rounding.NotCleanReason);
            DMesh3 plain = ExactMeshBoolean.Resolve(m);
            Assert.Equal(plain.TriangleCount, result.TriangleCount);
            Assert.Equal(plain.VertexCount, result.VertexCount);
        }

        [Fact]
        public void NoResult_SaysWhy()
        {
            DMesh3 m = Box();
            m.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            DMesh3 result = ExactMeshBoolean.Resolve(m, out ExactMeshBoolean run);
            Assert.Null(result);
            Assert.False(string.IsNullOrEmpty(run.Error));
        }
    }
}
