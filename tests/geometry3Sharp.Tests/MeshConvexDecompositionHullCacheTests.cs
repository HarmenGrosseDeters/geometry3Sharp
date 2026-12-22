// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3130: probe hulls are reused only for the same points in the same order. </summary>
    public class MeshConvexDecompositionHullCacheTests
    {
        static List<Vector3d> Points(int seed)
        {
            var rng = new Random(seed);
            var points = new List<Vector3d>();
            for (int i = 0; i < 100; ++i)
                points.Add(new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()));
            return points;
        }

        [Fact]
        public void TheSamePoints_GiveTheStoredHull_AndAnyOtherPointsDoNot()
        {
            var cache = new MeshConvexDecomposition.ProbeHullCache();
            List<Vector3d> points = Points(1);
            ConvexHull3 hull = cache.Compute(points);
            Assert.Equal(ConvexHull3.HullStatus.Success, hull.Status);
            Assert.Same(hull, cache.Compute(new List<Vector3d>(points)));
            Assert.Equal(1, cache.Hits);

            // one bit, the order and the count each make another point set
            var moved = new List<Vector3d>(points);
            moved[99] = new Vector3d(moved[99].x, moved[99].y, BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(moved[99].z) + 1));
            var swapped = new List<Vector3d>(points);
            (swapped[0], swapped[1]) = (swapped[1], swapped[0]);
            var shorter = points.GetRange(0, 99);
            foreach (List<Vector3d> other in new[] { moved, swapped, shorter })
                Assert.NotSame(hull, cache.Compute(other));
            Assert.Equal(1, cache.Hits);

            // the caller's list may change afterwards
            points[0] = new Vector3d(5, 5, 5);
            Assert.NotSame(hull, cache.Compute(points));
            Assert.Same(hull, cache.Compute(Points(1)));
        }

        [Fact]
        public void AFullCache_StillComputes()
        {
            var cache = new MeshConvexDecomposition.ProbeHullCache();
            var big = new List<Vector3d>(MeshConvexDecomposition.ProbeHullCache.MaxPoints);
            for (int i = 0; i < MeshConvexDecomposition.ProbeHullCache.MaxPoints; ++i)
                big.Add(new Vector3d(i & 1, (i >> 1) & 1, (i >> 2) & 1));
            Assert.Equal(ConvexHull3.HullStatus.Success, cache.Compute(big).Status);
            List<Vector3d> points = Points(2);
            ConvexHull3 first = cache.Compute(points), second = cache.Compute(points);
            Assert.NotSame(first, second);
            Assert.Equal(first.Volume, second.Volume);
        }
    }
}
