using System;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // The exact volume of ConvexHull3 is computed on first use, from the hull as computed.
    public class ConvexHull3LazyVolumeTests
    {
        static Vector3d[] Cloud(int seed, int count)
        {
            var r = new Random(seed);
            return Enumerable.Range(0, count).Select(i => new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5).Normalized).ToArray();
        }

        [Fact]
        public void ComputeLeavesTheVolumeToItsFirstReader()
        {
            var hull = new ConvexHull3(Cloud(1, 2000));
            Assert.True(hull.Compute());
            long before = GC.GetAllocatedBytesForCurrentThread();
            double volume = hull.Volume;
            long first = GC.GetAllocatedBytesForCurrentThread() - before;
            before = GC.GetAllocatedBytesForCurrentThread();
            double again = hull.Volume;
            long second = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(first > 100_000, $"first read allocated {first} bytes: computed in Compute()");
            Assert.Equal(0, second);
            Assert.Equal(volume, again);
        }

        [Fact]
        public void TheVolumeIsThatOfTheComputedHullNotOfTheCallersArrays()
        {
            var a = new ConvexHull3(Cloud(2, 200));
            var b = new ConvexHull3(Cloud(2, 200));
            Assert.True(a.Compute() && b.Compute());
            Array.Clear(b.HullVertices, 0, b.HullVertices.Length);
            Array.Clear(b.HullTriangles, 0, b.HullTriangles.Length);
            Assert.True(a.Volume > 3);
            Assert.Equal(a.Volume, b.Volume);
            Assert.True(a.ComputeExactVolume(out BigInteger na, out BigInteger da));
            Assert.True(b.ComputeExactVolume(out BigInteger nb, out BigInteger db));
            Assert.Equal((na, da), (nb, db));
        }

        [Fact]
        public void ComputeAgainForgetsTheVolume()
        {
            var points = Cloud(3, 100);
            var hull = new ConvexHull3(points);
            Assert.True(hull.Compute());
            double volume = hull.Volume;
            for (int i = 0; i < points.Length; ++i)
                points[i] *= 2;
            Assert.True(hull.Compute());
            Assert.Equal(8 * volume, hull.Volume);
            for (int i = 0; i < points.Length; ++i)
                points[i].z = 0;
            Assert.False(hull.Compute());
            Assert.Equal(0, hull.Volume);
            Assert.False(hull.ComputeExactVolume(out _, out _));
        }

        [Fact]
        public void ConcurrentFirstReadsAgree()
        {
            var expected = new ConvexHull3(Cloud(4, 500));
            Assert.True(expected.Compute());
            double volume = expected.Volume;
            for (int round = 0; round < 10; ++round) {
                var hull = new ConvexHull3(Cloud(4, 500));
                Assert.True(hull.Compute());
                var read = new double[8];
                Parallel.For(0, read.Length, i => read[i] = hull.Volume);
                Assert.All(read, v => Assert.Equal(volume, v));
            }
        }
    }
}
