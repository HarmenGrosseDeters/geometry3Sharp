using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a way that turns at an inner corner with a flat vertex 1e-7 behind it was reported far too long (#3424). Public API only: this file also compiles against the library before the fix and fails there </summary>
    public class PolyhedralGeodesicInnerCornerTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        // the smallest L (PolyhedralGeodesicCheckedRunTests.SmallL) with a longer edge behind 8 (found by round 2 of the review of #3453): the detour of the lost rays grows away from 8, its value at 8 is not enough. 7 was 2.634
        [Fact]
        public void LongerL_TurnsAtTheInnerCorner()
        {
            const double u = 1.0 / (1 << 26); var m = new DMesh3();
            foreach (var (x, y) in new[] { (0.0, 0.0), (2, 0), (0, 1), (1, 1), (1, 2), (29 * u, 1), (2, 16 * u), (2.015625, 2), (1 + 6 * u, 1 + 6 * u), (1.5, 2), (1.25 + 3 * u, 1 + 7 * u), (2 - 96 * u, 64 * u) }) m.AppendVertex(new Vector3d(x, y, 0));
            foreach (var (a, b, c) in new[] { (0, 5, 2), (5, 11, 3), (1, 5, 0), (5, 1, 11), (6, 8, 3), (9, 6, 7), (8, 6, 10), (8, 4, 3), (4, 6, 9), (6, 4, 10), (4, 8, 10), (11, 6, 3), (11, 1, 6) }) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { 2 }));
            Assert.InRange(g.Distance[7], 2.425304928997651 - g.MaxErrorBound - 1e-12, 2.425304928997651 + 1e-9);
            PolyhedralGeodesicPath path = g.TracePath(7); if (path.Status != PolyhedralGeodesicPathStatus.TraceFailed) { Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status); Assert.InRange(path.Distance, 2.4253049, 2.425305); }
        }
    }
}
