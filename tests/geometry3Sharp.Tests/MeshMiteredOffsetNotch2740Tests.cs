using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2740 probe: the result distance check accepts a vertex at 0.93 d (bound 0.90 d); a 0.99 d bound would refuse it, and a vertex at 0.998 d passes both
    public class MeshMiteredOffsetNotch2740Tests
    {
        static DMesh3 Box(double h)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d((i & 1) == 0 ? -h : h, (i & 2) == 0 ? -h : h, (i & 4) == 0 ? -h : h));
            int[][] f = { new[]{0,2,1}, new[]{1,2,3}, new[]{4,5,6}, new[]{5,7,6}, new[]{0,1,4}, new[]{1,5,4}, new[]{2,6,3}, new[]{3,6,7}, new[]{0,4,2}, new[]{2,4,6}, new[]{1,3,5}, new[]{3,7,5} };
            foreach (var t in f) m.AppendTriangle(t[0], t[1], t[2]);
            return m;
        }

        static double MinDist(DMesh3 res, DMesh3 input)
        {
            var tree = new DMeshAABBTree3(input, true);
            double min = double.MaxValue;
            foreach (int vid in res.VertexIndices()) { tree.FindNearestTriangleByClosestPoint(res.GetVertex(vid), out double d); if (d < min) min = d; }
            return min;
        }

        [Theory]
        [InlineData(0.998, true, true)]
        [InlineData(0.93, true, false)]
        [InlineData(0.85, false, false)]
        public void NotchAtFactor(double factor, bool passesNow, bool passes099)
        {
            const double d = 0.1;
            var input = Box(1.0);
            var res = Box(1.0 + d);
            // a notch: the corner vertex 7 is pulled in along the diagonal so that it lies at factor * d from the input
            res.SetVertex(7, new Vector3d(1.0 + factor * d, 1.0, 1.0));
            double dist = MinDist(res, input) / d;
            Assert.InRange(dist, factor - 1e-9, factor + 1e-9);
            bool ok = MeshMiteredOffset.verify_result_distances_core(res, input, null, d, MeshMiteredOffset.OffsetModes.Outward, 4.0, CancellationToken.None, out _, out _);
            Assert.Equal(passesNow, ok);
            Assert.Equal(passes099, dist >= 0.99);
        }
    }
}
