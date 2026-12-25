using System;
using System.Threading;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_TriangleDeviationBounds_A_ConfirmedTests
    {
        [Fact]
        public void CoveringRadius_SharpAcuteTriangle_UpperBoundAndIsWithinNotBelowExactDistance()
        {
            double h = 7e-6;
            Vector3d p0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d p1 = new Vector3d(1.0, -h, 0.0);
            Vector3d p2 = new Vector3d(1.0, h, 0.0);

            DMesh3 target = new DMesh3();
            int v0 = target.AppendVertex(p0);
            int v1 = target.AppendVertex(new Vector3d(-0.1, -0.1, 0.0));
            int v2 = target.AppendVertex(new Vector3d(-0.1, 0.1, 0.0));
            int t0 = target.AppendTriangle(v0, v1, v2);

            int v3 = target.AppendVertex(p1);
            int v4 = target.AppendVertex(new Vector3d(1.1, -h, 0.0));
            int v5 = target.AppendVertex(new Vector3d(1.1, -0.1, 0.0));
            int t1 = target.AppendTriangle(v3, v4, v5);

            int v6 = target.AppendVertex(p2);
            int v7 = target.AppendVertex(new Vector3d(1.1, 0.1, 0.0));
            int v8 = target.AppendVertex(new Vector3d(1.1, h, 0.0));
            int t2 = target.AppendTriangle(v6, v7, v8);

            DMeshAABBTree3 tree = new DMeshAABBTree3(target, true);
            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target);

            double exactDist = 0.5 + 0.5 * h * h;
            double ub = bounds.UpperBound(p0, p1, p2, 0.0, 0.0, 0.0, t0, t1, t2, 0.0);
            Assert.True(ub >= exactDist - 1e-14);
            Assert.False(bounds.IsWithin(tree, p0, p1, p2, 0.500000000022));

            double lower;
            double upper;
            Vector3d worst;
            bounds.MaxDistance(tree, p0, p1, p2, 0.0, 0.0, 0.0, t0, t1, t2, 1.0, 100, out lower, out upper, out worst);
            Assert.True(upper >= exactDist - 1e-14);
        }

        [Fact]
        public void CoveredByFlatRegion_WrongDistanceQueryCache_IgnoresAndDoesNotPolluteCache()
        {
            DMesh3 target = new DMesh3();
            int n = 6;
            int[,] vid = new int[n + 1, n + 1];
            for (int iy = 0; iy <= n; ++iy) {
                for (int ix = 0; ix <= n; ++ix) {
                    vid[ix, iy] = target.AppendVertex(new Vector3d(ix, iy, 0.0));
                }
            }
            for (int iy = 0; iy < n; ++iy) {
                for (int ix = 0; ix < n; ++ix) {
                    target.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    target.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            }

            DMeshAABBTree3 tree = new DMeshAABBTree3(target, true);
            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target);
            Assert.True(bounds.PrepareFlatRegions(1.0));

            Vector3d a = new Vector3d(2.1, 2.0, 0.1);
            Vector3d b = new Vector3d(3.0, 2.0, 0.1);
            Vector3d c = new Vector3d(2.1, 2.8, 0.1);
            Vector3d centroid = (a + b + c) / 3.0;

            Assert.True(bounds.CoveredByFlatRegion(tree, a, b, c, 1.0, 10, null));

            TriangleDeviationBounds.QueryCache cache1 = new TriangleDeviationBounds.QueryCache(tree, 0.01);
            double d1;
            Assert.Equal(-1, bounds.NearestWithin(tree, centroid, cache1, out d1));
            Assert.True(bounds.CoveredByFlatRegion(tree, a, b, c, 1.0, 10, cache1));

            TriangleDeviationBounds.QueryCache cache2 = new TriangleDeviationBounds.QueryCache(tree, 0.01);
            Assert.True(bounds.CoveredByFlatRegion(tree, a, b, c, 1.0, 10, cache2));
            double d2;
            Assert.Equal(-1, bounds.NearestWithin(tree, centroid, cache2, out d2));
        }

        [Fact]
        public void PatchBound_ZeroMaxPatchTriangles_FreshThreadReturnsPositiveInfinity()
        {
            DMesh3 target = new DMesh3();
            int v0 = target.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = target.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = target.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int tid = target.AppendTriangle(v0, v1, v2);

            TriangleDeviationBounds bounds = new TriangleDeviationBounds(target);
            bounds.PatchBound = true;
            bounds.MaxPatchTriangles = 0;

            double result = double.NaN;
            Exception caught = null;
            Thread thread = new Thread(() => {
                try {
                    result = bounds.patch_bound(
                        new Vector3d(0.0, 0.0, 0.1),
                        new Vector3d(1.0, 0.0, 0.1),
                        new Vector3d(0.0, 1.0, 0.1),
                        tid, tid, tid);
                } catch (Exception ex) {
                    caught = ex;
                }
            });
            thread.Start();
            thread.Join();

            Assert.Null(caught);
            Assert.True(double.IsPositiveInfinity(result));
        }
    }
}
