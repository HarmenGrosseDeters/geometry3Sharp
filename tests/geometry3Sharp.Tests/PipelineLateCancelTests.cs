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

        // both places where the pipeline repairs an input hand the repair its token
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ThePipeline_GivesItsRepairTheToken(bool onRefusal)
        {
            DMesh3 open = new GridBox3Generator { EdgeVertices = 5 }.Generate().MakeDMesh();
            open.RemoveTriangle(0);
            DMesh3 tool = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            using var source = new CancellationTokenSource();
            int repairs = 0;
            var p = new SolidBooleanPipeline(open, tool, ExactMeshBoolean.Operations.Difference) {
                Cancellation = source.Token, RepairOnRefusal = onRefusal, SkipAutoRepairForTests = !onRefusal,
                RobustRepairSetupForTests = r => { ++repairs; Assert.True(r.Cancellation == source.Token); }
            };
            if (!onRefusal)
                p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
            p.Compute();
            Assert.True(repairs > 0, p.Error);
        }

        // (CancelF stays false here, so that only the token can stop a resolve)
        [Fact]
        public void OneExactResolve_StopsForTheToken()
        {
            Assert.NotNull(new MeshRobustRepair(TwoSpheres()).resolved(TwoSpheres()));
            var cancelled = new MeshRobustRepair(TwoSpheres()) { Cancellation = new CancellationToken(true) };
            Assert.Null(cancelled.resolved(TwoSpheres()));
        }

        // the token cancelled between two questions of CancelF: the resolve of the exact stage that starts then ends at once
        [Fact]
        public void TheExactStageResolve_GetsTheToken()
        {
            bool stopped = false;
            for (int k = 1; k <= 60 && !stopped; ++k) {
                using var source = new CancellationTokenSource();
                int n = 0, at = k;
                var r = new MeshRobustRepair(TwoSpheres()) { Cancellation = source.Token, CancelF = () => { if (++n == at) source.Cancel(); return false; } };
                r.Apply();
                stopped = r.ExactResolveReason == "resolve failed";
            }
            Assert.True(stopped);
        }

        [Fact]
        public void TheExactResolveStage_StopsForTheToken()
        {
            var plain = new MeshRobustRepair(TwoSpheres());
            Assert.True(plain.Apply(), plain.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, plain.ResultPath);
            var cancelled = new MeshRobustRepair(TwoSpheres()) { Cancellation = new CancellationToken(true) };
            // (the token alone also ends the call: CancelF is not set)
            Assert.False(cancelled.Apply());
            Assert.Equal("cancelled", cancelled.ResultReason);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.ExactResolve, cancelled.ResultPath);
        }
    }
}
