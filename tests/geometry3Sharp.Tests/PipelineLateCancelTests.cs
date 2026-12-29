using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4691: the exact resolves inside MeshRobustRepair see the token of SolidBooleanPipeline, so a cancel does not wait for their end
    public class PipelineLateCancelTests
    {
        static DMesh3 TwoSpheres()
        {
            DMesh3 a = new Sphere3Generator_NormalizedCube { EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 b = new DMesh3(a);
            MeshTransforms.Translate(b, new Vector3d(0.7, 0.1, 0.05));
            MeshEditor.Append(a, b);
            return a;
        }

        // (CancelF stays false here, so that only the token can stop a resolve)
        [Fact]
        public void OneExactResolve_StopsForTheToken()
        {
            Assert.NotNull(new MeshRobustRepair(TwoSpheres()).resolved(TwoSpheres()));
            var cancelled = new MeshRobustRepair(TwoSpheres()) { Cancellation = new CancellationToken(true) };
            Assert.Null(cancelled.resolved(TwoSpheres()));
        }

        [Fact]
        public void TheExactResolveStage_StopsForTheToken()
        {
            var plain = new MeshRobustRepair(TwoSpheres());
            Assert.True(plain.Apply(), plain.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, plain.ResultPath);
            var cancelled = new MeshRobustRepair(TwoSpheres()) { Cancellation = new CancellationToken(true) };
            cancelled.Apply();
            Assert.NotEqual(MeshRobustRepair.ResultPaths.ExactResolve, cancelled.ResultPath);
        }
    }
}
