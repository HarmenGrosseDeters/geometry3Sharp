using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The #2363 probe switches (wedge apex with one shifted face, corner clipped in the absolute frame): off by default. They are process-wide statics, so no test switches them on (parallel tests would see them); the canary under every variant runs in the driver (benchmarks/MeshMiteredOffsetThingi, one process per case). </summary>
        public class MeshMiteredOffsetTests_ProbeSwitches
    {
        [Fact]
        public void SwitchesAreOffByDefault()
        {
            Assert.False(MeshMiteredOffset.WedgeApexShiftConsistentEnabled);
            Assert.False(MeshMiteredOffset.CornerAbsoluteFrameEnabled);
        }
    }
}
