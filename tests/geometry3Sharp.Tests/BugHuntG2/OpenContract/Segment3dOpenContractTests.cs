using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Segment3dOpenContractTests
    {
        [Fact]
        public void Constructor_NonUnitDirection_ShouldProduceConsistentGeometryAndNormalizedTangent()
        {
            // Segment3d(center, direction, extent) does not document a unit-length precondition or normalize direction.
            // Passing direction = (2, 0, 0) and extent = 5 gives P0 = (-10, 0, 0), P1 = (10, 0, 0) (span 20),
            // yet Length = 10, TangentT = (2, 0, 0) (not normalized), and for point p = (2, 0, 0) on [P0, P1],
            // DistanceSquared returns 36 and NearestPoint returns (8, 0, 0).
            var seg = new Segment3d(Vector3d.Zero, new Vector3d(2.0, 0.0, 0.0), 5.0);
            var onSeg = new Vector3d(2.0, 0.0, 0.0);

            double d2 = seg.DistanceSquared(onSeg);
            Vector3d nearest = seg.NearestPoint(onSeg);
            Vector3d tangent = seg.TangentT(0.5);

            Assert.True(d2 < 1e-12 && nearest.Distance(onSeg) < 1e-12 && tangent.IsNormalized,
                string.Format("Expected d2 = 0, nearest = (2,0,0), normalized tangent; got d2 = {0:G17}, nearest = {1}, tangent = {2}",
                    d2, nearest, tangent));
        }

        [Fact]
        public void Constructor_NegativeExtent_ShouldNotReturnNegativeLengthAndWrongDistance()
        {
            // Segment3d(center, direction, extent) accepts extent = -5 without rejecting or normalizing it.
            // Length becomes -10, and DistanceSquared(Center) returns 25 (distance to P1 = (-5,0,0)) instead of 0.
            var seg = new Segment3d(Vector3d.Zero, Vector3d.AxisX, -5.0);

            double len = seg.Length;
            double d2Center = seg.DistanceSquared(Vector3d.Zero);
            Vector3d nearestCenter = seg.NearestPoint(Vector3d.Zero);

            Assert.True(len >= 0.0 && d2Center < 1e-12 && nearestCenter.Distance(Vector3d.Zero) < 1e-12,
                string.Format("Expected non-negative Length and 0 distance at Center; got Length = {0:G17}, d2 = {1:G17}, nearest = {2}",
                    len, d2Center, nearestCenter));
        }
    }
}
