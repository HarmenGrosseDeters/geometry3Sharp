using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class CurveUtilsBugHuntTests
    {
        [Fact]
        public void InPlaceSmooth_OpenCurveSubrange_DoesNotMutateVertexAtIEnd()
        {
            var verts = new List<Vector3d>
            {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 2, 0),
                new Vector3d(2, 0, 0),
                new Vector3d(3, 4, 0),
                new Vector3d(4, 0, 0),
                new Vector3d(5, 0, 0)
            };
            Vector3d expectedAtEnd = verts[3];

            // Half-open range [1, 3) (consistent with 4-arg overload, bClosed=true, and IterativeSmooth):
            // only indices 1 and 2 should be smoothed; vertex 3 must remain untouched.
            CurveUtils.InPlaceSmooth(verts, 1, 3, 0.5, 1, false);

            Assert.Equal(expectedAtEnd.x, verts[3].x, 12);
            Assert.Equal(expectedAtEnd.y, verts[3].y, 12);
            Assert.Equal(expectedAtEnd.z, verts[3].z, 12);

            // Empty half-open range [2, 2) must be a no-op.
            var emptyRangeVerts = new List<Vector3d>
            {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 2, 0),
                new Vector3d(2, 0, 0),
                new Vector3d(3, 4, 0),
                new Vector3d(4, 0, 0)
            };
            Vector3d expectedAtTwo = emptyRangeVerts[2];
            CurveUtils.InPlaceSmooth(emptyRangeVerts, 2, 2, 0.5, 1, false);

            Assert.Equal(expectedAtTwo.x, emptyRangeVerts[2].x, 12);
            Assert.Equal(expectedAtTwo.y, emptyRangeVerts[2].y, 12);
            Assert.Equal(expectedAtTwo.z, emptyRangeVerts[2].z, 12);
        }

        [Fact]
        public void FindClosestRayIntersection_DirectHitFromDistantOrigin_ReturnsTrue()
        {
            // Unit-length segment centered at origin, tube radius 0.5 (all values O(1)).
            var curve = new DCurve3(new List<Vector3d>
            {
                new Vector3d(0, 0, -0.5),
                new Vector3d(0, 0, 0.5)
            }, false);
            double segRadius = 0.5;
            double dist = 1e8;

            // 45-degree diagonal ray aimed directly through segment center (0, 0, 0).
            // All coordinates are <= 1e8 (well within realistic bounds <= 1e9).
            Vector3d dir = new Vector3d(1, 1, 0).Normalized;
            Ray3d ray = new Ray3d(-dist * dir, dir);

            // Independent verification: ray passes directly through segment center (0, 0, 0).
            Segment3d seg = curve.GetSegment(0);
            double dSqr = DistRay3Segment3.SquaredDistance(ref ray, ref seg, out double refT, out _);
            Assert.True(dSqr < 1e-12, $"Setup error: expected direct hit, got dSqr={dSqr}");

            bool hit = CurveUtils.FindClosestRayIntersection(curve, segRadius, ray, out double minRayT);
            Assert.True(hit, $"Expected direct center hit along (1,1,0) from distance {dist}, but FindClosestRayIntersection returned false (DistRay3Segment3 dSqr={dSqr}, refT={refT})");
            Assert.True(Math.Abs(minRayT - dist) < 1e-3, $"Expected minRayT~={dist}, got {minRayT}");
        }

        [Fact]
        public void FindClosestRayIntersection_CollinearRay_ReturnsNearIntersectionNotFarEndpoint()
        {
            // Case 1: Ray collinear with segment [10, 20] along +X hits at t=10..20.
            // Closest intersection is at t=10 (or <= 10 for tube entry), not far endpoint t=20.
            var segAhead = new DCurve3(new List<Vector3d>
            {
                new Vector3d(10, 0, 0),
                new Vector3d(20, 0, 0)
            }, false);
            var ray = new Ray3d(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));

            bool hit1 = CurveUtils.FindClosestRayIntersection(segAhead, 0.5, ray, out double t1);
            Assert.True(hit1);
            Assert.True(t1 <= 10.0 + 1e-6, $"Expected closest hit t <= 10.0 on collinear segment [10,20], got {t1}");

            // Case 2: Ray origin lies directly on the segment at (3, 0, 0), pointing +X.
            // Closest intersection is t = 0, not far endpoint t = 7.
            var segContainingOrigin = new DCurve3(new List<Vector3d>
            {
                new Vector3d(0, 0, 0),
                new Vector3d(10, 0, 0)
            }, false);
            var rayOnSeg = new Ray3d(new Vector3d(3, 0, 0), new Vector3d(1, 0, 0));

            bool hit2 = CurveUtils.FindClosestRayIntersection(segContainingOrigin, 0.5, rayOnSeg, out double t2);
            Assert.True(hit2);
            Assert.True(t2 <= 1e-6, $"Expected closest hit t = 0 when ray origin lies on segment, got {t2}");
        }

        [Fact]
        public void IWrappedCurve3d_EmptyOpenCurve_SegmentCountIsZero()
        {
            var emptyOpen = new IWrappedCurve3d
            {
                VertexList = new List<Vector3d>(),
                Closed = false
            };

            Assert.Equal(0, emptyOpen.VertexCount);
            Assert.Equal(0, emptyOpen.SegmentCount);

            var defaultCurve = new IWrappedCurve3d();
            Assert.Equal(0, defaultCurve.VertexCount);
            Assert.Equal(0, defaultCurve.SegmentCount);
        }
    }
}
