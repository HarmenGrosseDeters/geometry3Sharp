using System;
using System.Threading;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_TriangleDeviationBounds_B_ConfirmedTests
    {
        [Fact]
        public void UpperBound_AcuteNeedleTriangle_DoesNotUnderestimateCircumcenterDistance()
        {
            double L = 1000000.0;
            double h = 5.7;
            Vector3d p0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d p1 = new Vector3d(L, h, 0.0);
            Vector3d p2 = new Vector3d(L, -h, 0.0);

            DMesh3 target = new DMesh3();
            int a0 = target.AppendVertex(p0);
            int a1 = target.AppendVertex(new Vector3d(-1.0, 1.0, 0.0));
            int a2 = target.AppendVertex(new Vector3d(-1.0, -1.0, 0.0));
            int t0 = target.AppendTriangle(a0, a1, a2);

            int b0 = target.AppendVertex(p1);
            int b1 = target.AppendVertex(new Vector3d(L + 1.0, h, 0.0));
            int b2 = target.AppendVertex(new Vector3d(L + 1.0, h + 1.0, 0.0));
            int t1 = target.AppendTriangle(b0, b1, b2);

            int c0 = target.AppendVertex(p2);
            int c1 = target.AppendVertex(new Vector3d(L + 1.0, -h - 1.0, 0.0));
            int c2 = target.AppendVertex(new Vector3d(L + 1.0, -h, 0.0));
            int t2 = target.AppendTriangle(c0, c1, c2);

            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target);
            double ub = bounds.UpperBound(p0, p1, p2, 0.0, 0.0, 0.0, t0, t1, t2, 0.0);

            double exactCircumcenterDistance = 500000.000016245;
            Assert.True(ub >= exactCircumcenterDistance - 1e-9);
        }

        [Fact]
        public void CoveredByFlatRegion_MismatchedQueryCache_IsIgnoredAndNotPoisoned()
        {
            int n = 6;
            DMesh3 target = new DMesh3();
            int[,] vid = new int[n + 1, n + 1];
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    vid[x, y] = target.AppendVertex(new Vector3d(x, y, 0.0));
            for (int y = 0; y < n; ++y) {
                for (int x = 0; x < n; ++x) {
                    target.AppendTriangle(vid[x, y], vid[x + 1, y], vid[x + 1, y + 1]);
                    target.AppendTriangle(vid[x, y], vid[x + 1, y + 1], vid[x, y + 1]);
                }
            }

            DMeshAABBTree3 spatial = new DMeshAABBTree3(target, true);
            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target);
            Assert.True(bounds.PrepareFlatRegions(0.5));

            Vector3d a = new Vector3d(2.0, 2.0, 0.05);
            Vector3d b = new Vector3d(4.0, 2.0, 0.05);
            Vector3d c = new Vector3d(3.0, 4.0, 0.05);
            Vector3d centroid = (a + b + c) / 3.0;

            Assert.True(bounds.CoveredByFlatRegion(spatial, a, b, c, 0.5, 10, null));

            TriangleDeviationBounds.QueryCache prePopulated = new TriangleDeviationBounds.QueryCache(spatial, 0.01);
            double d0;
            Assert.Equal(-1, bounds.NearestWithin(spatial, centroid, prePopulated, out d0));
            Assert.True(bounds.CoveredByFlatRegion(spatial, a, b, c, 0.5, 10, prePopulated));

            TriangleDeviationBounds.QueryCache emptySmallCache = new TriangleDeviationBounds.QueryCache(spatial, 0.01);
            Assert.True(bounds.CoveredByFlatRegion(spatial, a, b, c, 0.5, 10, emptySmallCache));
            double d1;
            Assert.Equal(-1, bounds.NearestWithin(spatial, centroid, emptySmallCache, out d1));
        }

        [Fact]
        public void PatchBound_ZeroMaxPatchTriangles_OnFreshThread_ReturnsPositiveInfinity()
        {
            DMesh3 target = new DMesh3();
            int v0 = target.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = target.AppendVertex(new Vector3d(4.0, 0.0, 0.0));
            int v2 = target.AppendVertex(new Vector3d(0.0, 4.0, 0.0));
            int tid = target.AppendTriangle(v0, v1, v2);

            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target) {
                MaxPatchTriangles = 0
            };

            Vector3d p0 = new Vector3d(0.5, 0.5, 0.1);
            Vector3d p1 = new Vector3d(1.5, 0.5, 0.1);
            Vector3d p2 = new Vector3d(0.5, 1.5, 0.1);

            double result = double.NaN;
            Exception caught = null;
            Thread worker = new Thread(() => {
                try {
                    result = bounds.patch_bound(p0, p1, p2, tid, tid, tid);
                } catch (Exception ex) {
                    caught = ex;
                }
            });
            worker.Start();
            worker.Join();

            Assert.Null(caught);
            Assert.True(double.IsPositiveInfinity(result));
        }
    }
}
