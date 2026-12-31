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

        // for positive finite x (Math.BitIncrement / BitDecrement do not exist on net48)
        static double NextUp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1);
        static double NextDown(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) - 1);

        static double BucketCostAtJ(int j)
        {
            long bits = ((long)j << 12) << 44;
            return BitConverter.Int64BitsToDouble(bits);
        }

        [Fact]
        public void GrowBuckets_TopLevelBitmask_EdgesAndSpecialValues()
        {
            // Cover j = 0, 63 (last bit of usedTop0), 64 (first bit of usedTop1), 127 (last bit of usedTop1)
            // plus special values including NaN, -0.0, +0.0, Epsilon, MaxValue, +Infinity.
            double[] vals = {
                0.0, -0.0, double.NaN, double.PositiveInfinity, double.Epsilon, double.MaxValue,
                BucketCostAtJ(0), BucketCostAtJ(1), BucketCostAtJ(63), BucketCostAtJ(64), BucketCostAtJ(127),
                NextUp(BucketCostAtJ(63)), NextDown(BucketCostAtJ(64)),
                1.0, 1.0 + 1e-15, 0.5
            };
            var buckets = new MeshChartSegmentation.GrowBuckets();
            var heap = new MeshChartSegmentation.GrowHeap(16);

            // Empty Peek / Pop
            Assert.False(buckets.Peek(out _, out _, out _));
            Assert.False(buckets.Pop(out _, out _, out _));

            // Push all boundary & special values with ties, verify Peek matches Pop and matches GrowHeap
            var rng = new Random(20261231);
            for (int i = 0; i < 600; ++i) {
                double c = vals[rng.Next(vals.Length)];
                int t = rng.Next(7), k = rng.Next(5);
                buckets.Push(c, t, k);
                heap.Push(c, t, k);
                if (i % 5 == 0) {
                    Assert.True(buckets.Peek(out double pc, out int pt, out int pk));
                    Assert.True(heap.Pop(out double hc, out int ht, out int hk));
                    Assert.True(buckets.Pop(out double bc, out int bt, out int bk));
                    Assert.Equal(Tuple.Create(hc, ht, hk), Tuple.Create(pc, pt, pk));
                    Assert.Equal(Tuple.Create(hc, ht, hk), Tuple.Create(bc, bt, bk));
                }
            }
            while (buckets.Peek(out double pc, out int pt, out int pk)) {
                Assert.True(heap.Pop(out double hc, out int ht, out int hk));
                Assert.True(buckets.Pop(out double bc, out int bt, out int bk));
                Assert.Equal(Tuple.Create(hc, ht, hk), Tuple.Create(pc, pt, pk));
                Assert.Equal(Tuple.Create(hc, ht, hk), Tuple.Create(bc, bt, bk));
            }
            Assert.False(heap.Pop(out _, out _, out _));
            Assert.False(buckets.Pop(out _, out _, out _));

            // Test Clear() across both usedTop0 and usedTop1, then reuse
            buckets.Push(BucketCostAtJ(63), 1, 2);
            buckets.Push(BucketCostAtJ(64), 3, 4);
            buckets.Push(BucketCostAtJ(127), 5, 6);
            buckets.Push(double.NaN, 0, 0);
            buckets.Push(double.PositiveInfinity, 9, 9);
            buckets.Clear();
            Assert.False(buckets.Peek(out _, out _, out _));
            Assert.False(buckets.Pop(out _, out _, out _));

            buckets.Push(BucketCostAtJ(64), 2, 1);
            buckets.Push(BucketCostAtJ(127), 4, 3);
            Assert.True(buckets.Peek(out double c1, out int t1, out int k1));
            Assert.Equal(Tuple.Create(BucketCostAtJ(64), 2, 1), Tuple.Create(c1, t1, k1));
            Assert.True(buckets.Pop(out double c2, out int t2, out int k2));
            Assert.Equal(Tuple.Create(BucketCostAtJ(64), 2, 1), Tuple.Create(c2, t2, k2));
            Assert.True(buckets.Pop(out double c3, out int t3, out int k3));
            Assert.Equal(Tuple.Create(BucketCostAtJ(127), 4, 3), Tuple.Create(c3, t3, k3));
            Assert.False(buckets.Pop(out _, out _, out _));
        }

        static DMesh3 BumpySphere(int sub, double bumpAmp)
        {
            DMesh3 m = UVAtlasTests.Sphere(sub);
            for (int vid = 0; vid < m.MaxVertexID; ++vid) {
                if (!m.IsVertex(vid)) continue;
                Vector3d p = m.GetVertex(vid);
                double s = 1.0 + bumpAmp * PortableMath.Sin(5 * p.x) * PortableMath.Cos(5 * p.y) * PortableMath.Sin(5 * p.z);
                m.SetVertex(vid, p * s);
            }
            return m;
        }

        static DMesh3 FlatGrid(int nx, int ny)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + nx + 2);
                    mesh.AppendTriangle(a, a + nx + 2, a + nx + 1);
                }
            return mesh;
        }

        static DMesh3 ScaleMesh(DMesh3 src, double s)
        {
            var m = new DMesh3(src);
            for (int vid = 0; vid < m.MaxVertexID; ++vid)
                if (m.IsVertex(vid))
                    m.SetVertex(vid, m.GetVertex(vid) * s);
            return m;
        }

        static int AssertIncrementalMatchesFull(DMesh3 mesh, double maxAngleDeg, int maxCharts, double compactness, int minCharts, int localFrom)
        {
            var tris = new List<int>(mesh.TriangleIndices());
            Assert.True(tris.Count >= MeshChartSegmentation.BucketQueueFrom);
            bool saved = MeshChartSegmentation.UseIncrementalFull;
            try {
                MeshChartSegmentation.UseIncrementalFull = false;
                int kFull = MeshChartSegmentation.Segment(mesh, tris, maxAngleDeg, maxCharts, compactness, 4, minCharts, out int[] lFull, out double aFull, localFrom);

                MeshChartSegmentation.IncrementalGrowHits = 0;
                MeshChartSegmentation.UseIncrementalFull = true;
                int kInc = MeshChartSegmentation.Segment(mesh, tris, maxAngleDeg, maxCharts, compactness, 4, minCharts, out int[] lInc, out double aInc, localFrom);
                int hits = MeshChartSegmentation.IncrementalGrowHits;

                Assert.Equal(kFull, kInc);
                Assert.Equal(BitConverter.DoubleToInt64Bits(aFull), BitConverter.DoubleToInt64Bits(aInc));
                Assert.Equal(lFull, lInc);
                return hits;
            } finally {
                MeshChartSegmentation.UseIncrementalFull = saved;
            }
        }

        [Fact]
        public void IncrementalFullGrowth_BitIdenticalToFullGrow()
        {
            DMesh3 torus = PortableTorus(2, 0.7, 128, 80); // 20,480 tris
            int torusHits = AssertIncrementalMatchesFull(torus, 10, 48, 0.1, 1, int.MaxValue);
            Assert.True(torusHits > 0, $"expected incremental grow hits on torus, got {torusHits}");
            AssertIncrementalMatchesFull(torus, 10, 48, 0.1, 1, MeshChartSegmentation.LocalFrom);

            // Bumpy sphere with >50k tris (exercises both global-only and LocalGrowth + Incremental mix)
            DMesh3 bumpy = BumpySphere(65, 0.18); // ~50k tris? ensure >= 50000
            if (bumpy.TriangleCount < MeshChartSegmentation.LocalFrom)
                bumpy = BumpySphere(80, 0.18);
            Assert.True(bumpy.TriangleCount >= MeshChartSegmentation.LocalFrom);
            int bumpyHits = AssertIncrementalMatchesFull(bumpy, 20, 64, 0.1, 1, int.MaxValue);
            Assert.True(bumpyHits >= 20, $"expected >= 20 incremental grow hits on bumpy sphere, got {bumpyHits}");
            AssertIncrementalMatchesFull(bumpy, 20, 64, 0.1, 1, MeshChartSegmentation.LocalFrom);

            // Flat grid >= 20,000 tris with Compactness = 0 (massive exact cost ties)
            DMesh3 flat = FlatGrid(101, 101); // 20,402 tris
            int flatHits = AssertIncrementalMatchesFull(flat, 50, 12, 0.0, 12, int.MaxValue);
            Assert.True(flatHits > 0, $"expected incremental grow hits on flat grid, got {flatHits}");

            // Power-of-two scale invariance and reuse check
            var tris = new List<int>(torus.TriangleIndices());
            int k1 = MeshChartSegmentation.Segment(torus, tris, 10, 48, 0.1, 4, 1, out int[] l1, out double a1, int.MaxValue);
            int k2 = MeshChartSegmentation.Segment(torus, tris, 10, 48, 0.1, 4, 1, out int[] l2, out double a2, int.MaxValue);
            Assert.Equal(k1, k2);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a1), BitConverter.DoubleToInt64Bits(a2));
            Assert.Equal(l1, l2);

            DMesh3 torusScaled = ScaleMesh(torus, 8.0);
            int ks = MeshChartSegmentation.Segment(torusScaled, tris, 10, 48, 0.1, 4, 1, out int[] ls, out double asd, int.MaxValue);
            Assert.Equal(k1, ks);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a1), BitConverter.DoubleToInt64Bits(asd));
            Assert.Equal(l1, ls);

            // Verify pinned hash still matches original binary heap / SortedSet output
            Assert.Equal(12583241830944746744UL, SegmentHash(torus, 10, 48));
        }

        static DMesh3 StretchedCurvedGrid(int nx, int ny)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= ny; ++j) {
                double v = (double)j / ny;
                double ev = v * v * v + 0.08 * v;
                for (int i = 0; i <= nx; ++i) {
                    double u = (double)i / nx;
                    double eu = u * u * u + 0.08 * u;
                    double x = 10.0 * eu;
                    double y = 10.0 * ev;
                    double z = 0.8 * PortableMath.Sin(4.0 * u) * PortableMath.Cos(4.0 * v) + 0.3 * eu;
                    mesh.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + nx + 2);
                    mesh.AppendTriangle(a, a + nx + 2, a + nx + 1);
                }
            return mesh;
        }

        static DMesh3 TwoComponentScaleContrastMesh(int nx, int ny)
        {
            var mesh = new DMesh3();
            // Component B: large wavy grid (splits first into many charts so each is < n/3, then splits again)
            for (int j = 0; j <= ny; ++j) {
                double v = (double)j / ny;
                for (int i = 0; i <= nx; ++i) {
                    double u = (double)i / nx;
                    double x = 20.0 + 10.0 * u;
                    double y = 10.0 * v;
                    double z = 1.6 * PortableMath.Sin(5.0 * u) * PortableMath.Cos(4.0 * v);
                    mesh.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + nx + 2);
                    mesh.AppendTriangle(a, a + nx + 2, a + nx + 1);
                }

            // Component A: tiny 20x10 wavy patch at 0.3x scale (above 0.05 sliver threshold, ~11x lower area/cost)
            // so A splits repeatedly interleaved with B's splits.
            int baseV = mesh.VertexCount;
            const int ax = 20, ay = 10;
            for (int j = 0; j <= ay; ++j) {
                double v = (double)j / ay;
                for (int i = 0; i <= ax; ++i) {
                    double u = (double)i / ax;
                    double x = 0.3 * u;
                    double y = 0.3 * v;
                    double z = 0.3 * 0.25 * PortableMath.Sin(8.0 * u) * PortableMath.Cos(6.0 * v);
                    mesh.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int j = 0; j < ay; ++j)
                for (int i = 0; i < ax; ++i) {
                    int a = baseV + j * (ax + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + ax + 2);
                    mesh.AppendTriangle(a, a + ax + 2, a + ax + 1);
                }
            return mesh;
        }

        [Fact]
        public void IncrementalFullGrowth_StretchedCurvedGrid_FastDrainAndProxyShift()
        {
            // High area contrast + asymmetric curvature: exercises !hasQ fast-drain
            // and proxy-only Lloyd updates where seeds stay unchanged (kills m5).
            DMesh3 grid = StretchedCurvedGrid(101, 101); // 20,402 tris
            int hits1 = AssertIncrementalMatchesFull(grid, 12, 32, 0.5, 1, int.MaxValue);
            Assert.True(hits1 >= 10, $"expected >= 10 incremental grow hits on stretched curved grid, got {hits1}");

            int hits2 = AssertIncrementalMatchesFull(grid, 15, 24, 1.0, 1, int.MaxValue);
            Assert.True(hits2 > 0, $"expected incremental grow hits with compactness=1.0, got {hits2}");

            // Large multi-chart wavy component + smaller wavy component (above sliver threshold):
            // A splits repeatedly between B's splits, exercising prevOrder retention across kept charts.
            DMesh3 twoComp = TwoComponentScaleContrastMesh(101, 101); // 20,802 tris
            int hits3 = AssertIncrementalMatchesFull(twoComp, 10, 48, 0.5, 2, int.MaxValue);
            Assert.True(hits3 >= 20, $"expected >= 20 incremental grow hits on two-component mesh, got {hits3}");
        }

        // a small grid with noisy, stretched, stepped (many equal costs) or flat heights
        static DMesh3 SmallGrid(Random rng)
        {
            int nx = rng.Next(6, 26), ny = rng.Next(6, 26), kind = rng.Next(4);
            double amp = 3 * rng.NextDouble();
            var mesh = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    double x = i, y = j, z = 0;
                    if (kind == 0) z = rng.Next(0, 3);
                    if (kind == 1) { x += 0.8 * rng.NextDouble(); y += 0.8 * rng.NextDouble(); z = amp * rng.NextDouble(); }
                    if (kind == 2) { x = 0.05 * i * i; y = 0.03 * j * j; z = amp * PortableMath.Sin(i + j); }
                    if (kind == 3) z = (i / 4 + j / 4) % 2 * 4;
                    mesh.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + nx + 2);
                    mesh.AppendTriangle(a, a + nx + 2, a + nx + 1);
                }
            return mesh;
        }

        [Fact]
        public void IncrementalGrowth_SmallRandomMeshes_SameLabelsAndPopOrderAsFullGrowth()
        {
            Assert.True(MeshChartSegmentation.UseIncrementalFull);      // the shipped default
            int checks = 0, wrong = 0;
            double[] compactness = { 0, 0.1, 1, 50 };
            try {
                MeshChartSegmentation.IncrementalOrderCheck = same => { ++checks; if (!same) ++wrong; };
                for (int seed = 0; seed < 60; ++seed) {
                    var rng = new Random(seed);
                    DMesh3 mesh = SmallGrid(rng);
                    var tris = new List<int>(mesh.TriangleIndices());
                    double c = compactness[rng.Next(4)];
                    int maxCharts = rng.Next(3, 100), lloyd = rng.Next(1, 5);
                    int localFrom = seed % 3 == 0 ? 1 : int.MaxValue;
                    MeshChartSegmentation.BucketQueueFromForTest = 0;       // (the binary heap: no incremental growth)
                    int k0 = MeshChartSegmentation.Segment(mesh, tris, 5, maxCharts, c, lloyd, 1, out int[] l0, out double a0, localFrom);
                    MeshChartSegmentation.BucketQueueFromForTest = 1;
                    int k1 = MeshChartSegmentation.Segment(mesh, tris, 5, maxCharts, c, lloyd, 1, out int[] l1, out double a1, localFrom);
                    Assert.True(k0 == k1 && a0.Equals(a1), $"seed {seed}");
                    Assert.Equal(l0, l1);
                }
            } finally {
                MeshChartSegmentation.BucketQueueFromForTest = 0;
                MeshChartSegmentation.IncrementalOrderCheck = null;
            }
            Assert.Equal(0, wrong);
            Assert.True(checks > 300, $"only {checks} incremental growths");
        }
    }
}
