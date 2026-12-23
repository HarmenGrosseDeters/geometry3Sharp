using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> (#2641) The last run of a mitered offset that was refused with a degenerate triangle left, through the internal test hooks. </summary>
    public class MeshMiteredOffsetLastRunTests
    {
        static MeshMiteredOffset Refused()
        {
            DMesh3 m = MeshMiteredOffsetDegenerateLeftTests.Block(22300);
            return new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.005 * m.CachedBounds.DiagonalLength };
        }

        // ExactMeshBoolean makes no joint sample for degenerate triangles alone where it has retry orders, so the last run asks for none
        [Fact]
        public void OnlyDegenerateTrianglesLeft_TheLastRunAsksForNoRetryOrders()
        {
            MeshMiteredOffset op = Refused();
            op.RepairRetryOrders = 3;
            var before = new HashSet<int>();
            var last = new HashSet<int>();
            op.BooleanCreatedHook = b => {
                (op.ConflictRuns == 0 ? before : last).Add(b.RoundingRetryOrders);
                if (op.ConflictRuns == 0)
                    b.RoundingRetryOrders = 0;      // (as if every order had failed)
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(new[] { 3 }, before);
            Assert.Equal(new[] { 0 }, last);
        }

        // an empty result of the last run is not verified: the refusal of the runs before stands
        [Fact]
        public void EmptyInTheLastRun_StaysRefused()
        {
            MeshMiteredOffset op = Refused();
            op.ConflictRunSetupForTests = () => op.Distance = op.Mesh.CachedBounds.DiagonalLength;
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Contains("degenerate triangles", op.Error);
            Assert.Null(op.Result);
        }
    }
}
