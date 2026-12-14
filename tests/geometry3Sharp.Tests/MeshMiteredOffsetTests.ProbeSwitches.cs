using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The #2363 probe switches (wedge apex with one shifted face, corner clipped in the absolute frame): off by default, and every combination leaves a clean canary solid clean. </summary>
    [Collection("MiteredOffsetProbeSwitches")]   // (process-wide statics: not in parallel with other tests of the switches)
    public class MeshMiteredOffsetTests_ProbeSwitches
    {
        static DMesh3 Prism(int n)
        {
            var m = new DMesh3();
            for (int z = 0; z < 2; ++z)
                for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), z));
            int c0 = m.AppendVertex(new Vector3d(0, 0, 0)), c1 = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i);
                m.AppendTriangle(c0, j, i); m.AppendTriangle(c1, n + i, n + j);
            }
            return m;
        }

        [Fact]
        public void SwitchesAreOffByDefault()
        {
            Assert.False(MeshMiteredOffset.WedgeApexShiftConsistentEnabled);
            Assert.False(MeshMiteredOffset.CornerAbsoluteFrameEnabled);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void CanaryPrism_StaysCleanUnderEveryVariant(bool apex, bool abs)
        {
            try {
                MiteredOffsetHooks.SetProbeSwitches(apex, abs);
                var op = new MeshMiteredOffset { Mesh = Prism(24), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05 * 2.2, MiterLimit = 4.0 };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
                Assert.True(op.RoundingClean);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.Equal(92, op.Result.TriangleCount);   // the same on master (checked by running the driver on master)
            }
            finally { MiteredOffsetHooks.SetProbeSwitches(false, false); }
        }
    }
}
