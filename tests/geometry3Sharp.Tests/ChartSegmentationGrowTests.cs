using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The chart growing of MeshChartSegmentation floods with a binary heap (GrowHeap) that must pop in the order of the
    /// SortedSet of Tuple(cost, triangle, chart) it replaced, so the segmentation (and every atlas) stays bit for bit the same.
    /// </summary>
    public class ChartSegmentationGrowTests
    {
        [Fact]
        public void GrowHeap_PopsInTupleOrder_WithTiesAndInterleavedPushes()
        {
            for (int seed = 0; seed < 20; ++seed) {
                var rng = new Random(seed);
                var heap = new MeshChartSegmentation.GrowHeap(4);
                var pending = new List<Tuple<double, int, int>>();   // multiset oracle: linear minimum by Tuple order
                for (int step = 0; step < 3000; ++step) {
                    if (rng.Next(3) != 0) {
                        // few distinct values: many ties and exact duplicates
                        double c = rng.Next(6) == 0 ? double.NaN : rng.Next(8) * 0.25;
                        int t = rng.Next(5), k = rng.Next(4);
                        heap.Push(c, t, k);
                        pending.Add(Tuple.Create(c, t, k));
                    } else if (pending.Count > 0) {
                        int mi = 0;
                        for (int i = 1; i < pending.Count; ++i)
                            if (((IComparable)pending[i]).CompareTo(pending[mi]) < 0) mi = i;
                        double c; int t, k;
                        Assert.True(heap.Pop(out c, out t, out k));
                        Assert.Equal(pending[mi], Tuple.Create(c, t, k));
                        pending.RemoveAt(mi);
                    }
                }
                double c2; int t2, k2;
                Assert.Equal(pending.Count > 0, heap.Pop(out c2, out t2, out k2));
            }
        }

        [Fact]
        public void GrowHeap_SortedDrain_MatchesSortedSet()
        {
            var rng = new Random(7);
            var heap = new MeshChartSegmentation.GrowHeap(2);
            var reference = new SortedSet<Tuple<double, int, int>>();
            for (int i = 0; i < 5000; ++i) {
                double c = rng.Next(10) == 0 ? double.NaN : rng.Next(20) * 0.5;
                int t = rng.Next(30), k = rng.Next(5);
                heap.Push(c, t, k);
                reference.Add(Tuple.Create(c, t, k));
            }
            Tuple<double, int, int> last = null;
            var drained = new List<Tuple<double, int, int>>();
            double pc; int pt, pk;
            while (heap.Pop(out pc, out pt, out pk)) {
                var cur = Tuple.Create(pc, pt, pk);
                if (last == null || !cur.Equals(last)) drained.Add(cur);   // the set holds one copy of a duplicate
                last = cur;
            }
            Assert.Equal(new List<Tuple<double, int, int>>(reference), drained);
        }

        // the bucket queue of large regions against the binary heap: costs across the whole double range (several share a
        // bucket, some differ only below the bucket bits), and pushes below the last popped cost
        [Fact]
        public void GrowBuckets_PopsLikeGrowHeap()
        {
            double[] special = { 0, -0.0, double.NaN, double.PositiveInfinity, double.Epsilon, double.MaxValue, 1, 1 + 1e-15 };
            for (int seed = 0; seed < 40; ++seed) {
                var rng = new Random(seed);
                var heap = new MeshChartSegmentation.GrowHeap(4);
                var buckets = new MeshChartSegmentation.GrowBuckets();
                for (int step = 0; step < 4000; ++step) {
                    if (rng.Next(5) < 3) {
                        double c = rng.Next(8) == 0 ? special[rng.Next(special.Length)]
                            : rng.Next(3) == 0 ? rng.Next(6) * 0.25
                            : (1 + rng.Next(1000) / 1000.0) * Math.Pow(2, rng.Next(-60, 60));
                        int t = rng.Next(5), k = rng.Next(4);
                        heap.Push(c, t, k);
                        buckets.Push(c, t, k);
                    } else
                        samePop(heap, buckets);
                }
                while (samePop(heap, buckets)) { }
            }
        }

        static bool samePop(MeshChartSegmentation.GrowQueue a, MeshChartSegmentation.GrowQueue b)
        {
            double ca, cb; int ta, ka, tb, kb;
            bool ra = a.Pop(out ca, out ta, out ka), rb = b.Pop(out cb, out tb, out kb);
            Assert.Equal(ra, rb);
            Assert.Equal(Tuple.Create(ca, ta, ka), Tuple.Create(cb, tb, kb));
            return ra;
        }

        // a region large enough for the bucket queue; the value is recorded with the binary heap (before GrowBuckets)
        [Fact]
        public void Segment_LargeRegion_UnchangedFromBinaryHeap()
        {
            DMesh3 mesh = PortableTorus(2, 0.7, 128, 80);
            Assert.True(mesh.TriangleCount >= MeshChartSegmentation.BucketQueueFrom);
            Assert.Equal(12583241830944746744UL, SegmentHash(mesh, 10, 48));
        }

        static ulong Hash(int[] labels, int n)
        {
            ulong h = 14695981039346656037UL;
            h = (h ^ (ulong)n) * 1099511628211UL;
            foreach (int l in labels) h = (h ^ (ulong)(uint)l) * 1099511628211UL;
            return h;
        }

        // torus on a grid, built with PortableMath so that the inputs (and the pinned hashes) are the same bits on every runtime
        static DMesh3 PortableTorus(double R, double r, int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * ((double)i / nu), v = 2 * Math.PI * ((double)j / nv);
                    mesh.AppendVertex(new Vector3d((R + r * PortableMath.Cos(v)) * PortableMath.Cos(u), (R + r * PortableMath.Cos(v)) * PortableMath.Sin(u), r * PortableMath.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int i1 = (i + 1) % nu, j1 = (j + 1) % nv;
                    int a = i * nv + j, b = i1 * nv + j, c = i1 * nv + j1, d = i * nv + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        static ulong SegmentHash(DMesh3 mesh, double angle, int maxCharts)
        {
            var tris = new List<int>(mesh.TriangleIndices());
            int[] labels; double maxAngle;
            int n = MeshChartSegmentation.Segment(mesh, tris, angle, maxCharts, 0.1, 4, 1, out labels, out maxAngle);
            return Hash(labels, n);
        }

        // values recorded with the SortedSet implementation (before GrowHeap)
        [Fact]
        public void Segment_Labels_UnchangedFromSortedSetImplementation()
        {
            Assert.Equal(4034224067151293091UL, SegmentHash(PortableTorus(2, 0.7, 28, 12), 50, 128));
            Assert.Equal(11390356011738669426UL, SegmentHash(UVAtlasTests.Sphere(14), 40, 64));
            Assert.Equal(14137722753230901237UL, SegmentHash(PortableTorus(2, 0.7, 60, 24), 30, 40));
        }

        // a flat grid: without Compactness every cost is 0, so many triangles are reached by several charts at the same
        // cost, and the chart with the lower number has to get them (value recorded before the skip of entries)
        [Fact]
        public void Segment_FlatGrid_TiesGoToTheLowerChart()
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= 14; ++j)
                for (int i = 0; i <= 14; ++i) mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 14; ++j)
                for (int i = 0; i < 14; ++i) {
                    int a = j * 15 + i;
                    mesh.AppendTriangle(a, a + 1, a + 16);
                    mesh.AppendTriangle(a, a + 16, a + 15);
                }
            int n = MeshChartSegmentation.Segment(mesh, new List<int>(mesh.TriangleIndices()), 50, 8, 0, 4, 8, out int[] labels, out _);
            Assert.Equal(8, n);
            Assert.Equal(15919497963139559721UL, Hash(labels, n));
        }
    }
}
