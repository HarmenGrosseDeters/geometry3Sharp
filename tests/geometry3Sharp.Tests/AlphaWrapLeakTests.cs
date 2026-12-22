using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The reproducer of #2965 and #3027 with the default options and without the API of the fix (AlphaWrapNarrowPassageTests has the
    /// rest), so it also runs, and fails, against the library before MeshAlphaWrap.GuardNarrowPassages.
    /// </summary>
    public class AlphaWrapLeakTests
    {
        // a closed block of 60 x 60 cells of 6 with height h as a point cloud: one point at a random place in every cell of the top and
        // the bottom, a lattice on the walls. No gap lets a ball of radius 10 through (two points of neighbouring cells are at most
        // 6 sqrt(5) = 13.4 apart).
        internal static List<Vector3d> Block(int seed, double h)
        {
            const int n = 60; const double s = 6;
            var rnd = new Random(seed);
            var p = new List<Vector3d>();
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    foreach (double z in new[] { 0.0, h })
                        p.Add(new Vector3d((i + rnd.NextDouble()) * s, (j + rnd.NextDouble()) * s, z + 0.05 * rnd.NextDouble()));
            for (int i = 0; i <= n; i++)
                for (double z = 0; z <= h; z += s) {
                    p.Add(new Vector3d(i * s, 0, z)); p.Add(new Vector3d(i * s, n * s, z));
                    p.Add(new Vector3d(0, i * s, z)); p.Add(new Vector3d(n * s, i * s, z));
                }
            return p;
        }

        static MeshAlphaWrap Wrap(List<Vector3d> points, double scale)
        {
            var w = new MeshAlphaWrap(points) { Alpha = 10 * scale, Offset = scale };
            Assert.True(w.Compute(), w.Status + " " + w.Error);
            return w;
        }

        // the size does not switch with the frame or the last bits of alpha (#2965, #3027): one state over translations and adjacent alphas
        [Theory]
        [InlineData(0, 0, 0)]
        [InlineData(-123.4, -765.4, 10.1)]
        [InlineData(324123.4, 5642765.4, -10.1)]
        [InlineData(0.3, 0.7, 0.1)]
        public void SampledBlock_OneSizeOverTranslationsAndAdjacentAlphas(double x, double y, double z)
        {
            List<Vector3d> pts = Block(2, 60);
            var t = new Vector3d(x, y, z);
            var sizes = new List<int> { Wrap(pts, 1).Result.TriangleCount };
            foreach (long ulps in new long[] { -1, 0, 1 }) {
                MeshAlphaWrap w = Wrap(pts.Select(p => p + t).ToList(), BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + ulps));
                Assert.Equal(0, w.Counts["pocket_cells"]);
                sizes.Add(w.Result.TriangleCount);
            }
            Assert.True(sizes.Max() <= 1.05 * sizes.Min(), string.Join(" ", sizes));
        }
    }
}
