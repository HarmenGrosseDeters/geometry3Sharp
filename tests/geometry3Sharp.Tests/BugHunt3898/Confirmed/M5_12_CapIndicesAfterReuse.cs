using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_12_CapIndicesAfterReuse
    {
        // startCapCenterIndex / endCapCenterIndex are the vertex indices of the cap centres, -1 for none (the initial value,
        // and what a fresh generator without caps gives). A second Generate() without caps has no cap centres.
        [Fact]
        public void GenerateWithoutCapsAfterCaps_ResetsTheIndices()
        {
            var gen = new Curve3Axis3RevolveGenerator() { Curve = new[] { new Vector3d(1, 0, 0), new Vector3d(1, 2, 0) } };
            gen.Generate();
            Assert.True(gen.startCapCenterIndex >= 0);
            gen.Capped = false;
            gen.Generate();
            Assert.Equal(-1, gen.startCapCenterIndex);
            Assert.Equal(-1, gen.endCapCenterIndex);
        }
    }
}
