// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression test for MeshAlphaWrap resetting UsedAlpha and UsedOffset on reuse with
    /// empty input (#3930 Wave B: F08).
    /// </summary>
    public class AlphaWrapReuseFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void MeshAlphaWrap_ReuseOnEmptyInput_ResetsUsedAlphaAndOffset()
        {
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var aw = new MeshAlphaWrap(box) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.True(aw.Compute());
            Assert.True(aw.UsedAlpha > 0 && aw.UsedOffset > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(aw.Result, checkSelfIntersections: true));

            aw.Mesh = new DMesh3();
            Assert.False(aw.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.EmptyInput, aw.Status);
            Assert.Equal(0.0, aw.UsedAlpha);
            Assert.Equal(0.0, aw.UsedOffset);

            var awFresh = new MeshAlphaWrap(new DMesh3()) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.False(awFresh.Compute());
            Assert.Equal(awFresh.UsedAlpha, aw.UsedAlpha);
            Assert.Equal(awFresh.UsedOffset, aw.UsedOffset);
        }
    }
}
