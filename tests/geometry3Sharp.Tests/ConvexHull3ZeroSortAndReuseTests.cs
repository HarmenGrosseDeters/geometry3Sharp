using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ConvexHull3ZeroSortAndReuseTests
    {
        static List<Vector3d> FibonacciSphere(int n, double radius)
        {
            var pts = new List<Vector3d>(n);
            double golden = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < n; ++i) {
                double y = 1.0 - (2.0 * (i + 0.5)) / n;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = golden * i;
                pts.Add(new Vector3d(Math.Cos(theta) * r * radius, y * radius, Math.Sin(theta) * r * radius));
            }
            return pts;
        }

        static void AssertIdenticalHull(ConvexHull3 a, ConvexHull3 b, bool checkOrigIndices = false, bool checkCalls = true)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Dimension, b.Dimension);
            Assert.Equal(a.HullVertices, b.HullVertices);
            if (checkOrigIndices)
                Assert.Equal(a.HullVertexIndices, b.HullVertexIndices);
            Assert.Equal(a.HullTriangles, b.HullTriangles);
            Assert.Equal(a.HullFacets.Length, b.HullFacets.Length);
            for (int i = 0; i < a.HullFacets.Length; ++i)
                Assert.Equal(a.HullFacets[i], b.HullFacets[i]);
            if (checkCalls)
                Assert.Equal(a.Orient3dCalls, b.Orient3dCalls);
        }

        sealed class ReadOnlyPointWrapper : IReadOnlyList<Vector3d>
        {
            readonly Vector3d[] data;
            public ReadOnlyPointWrapper(Vector3d[] data) { this.data = data; }
            public int Count => data.Length;
            public Vector3d this[int index] => data[index];
            public IEnumerator<Vector3d> GetEnumerator() => ((IEnumerable<Vector3d>)data).GetEnumerator();
            IEnumerator IEnumerable.GetEnumerator() => data.GetEnumerator();
        }

        [Fact]
        public void ZeroSort_DuplicatesAndTies_SmallestOriginalIndex_PointsAndMesh()
        {
            // Build > 64 points with heavy duplicates in reversed order, including duplicates at lex-min and lex-max.
            var pts = new List<Vector3d>();
            var baseCorners = new[] {
                new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0), new Vector3d(4, 4, 0),
                new Vector3d(0, 0, 4), new Vector3d(4, 0, 4), new Vector3d(0, 4, 4), new Vector3d(4, 4, 4)
            };
            // Put corners near the start, then interior points, then duplicate copies of every corner at higher indices.
            for (int i = baseCorners.Length - 1; i >= 0; --i)
                pts.Add(baseCorners[i]);
            for (int x = 0; x <= 4; ++x)
                for (int y = 0; y <= 4; ++y)
                    for (int z = 0; z <= 4; ++z)
                        pts.Add(new Vector3d(x, y, z));
            // Add trailing duplicates of all corners with -0.0 variants.
            for (int i = 0; i < baseCorners.Length; ++i) {
                Vector3d c = baseCorners[i];
                pts.Add(new Vector3d(c.x == 0 ? -0.0 : c.x, c.y == 0 ? -0.0 : c.y, c.z == 0 ? -0.0 : c.z));
            }
            Assert.True(pts.Count > 64);

            // Compute expected smallest index for each unique coordinate.
            var expectedMinIdx = new Dictionary<(double, double, double), int>();
            for (int i = 0; i < pts.Count; ++i) {
                Vector3d p = pts[i];
                var key = (p.x == 0.0 ? 0.0 : p.x, p.y == 0.0 ? 0.0 : p.y, p.z == 0.0 ? 0.0 : p.z);
                if (!expectedMinIdx.ContainsKey(key))
                    expectedMinIdx[key] = i;
            }

            foreach (bool merge in new[] { true, false }) {
                var h = new ConvexHull3(pts) { MergeCoplanarFaces = merge };
                Assert.True(h.Compute());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(h.Result, true));
                for (int i = 0; i < h.HullVertices.Length; ++i) {
                    Vector3d v = h.HullVertices[i];
                    Assert.Equal(expectedMinIdx[(v.x, v.y, v.z)], h.HullVertexIndices[i]);
                }
                if (merge) {
                    Assert.Equal(8, h.HullVertices.Length);
                    Assert.Equal(6, h.HullFacets.Length);
                    Assert.Equal(64.0, h.Volume);
                }

                // Permutation invariance for both merged and unmerged (> 64 unsorted path).
                var rng = new Random(12345);
                for (int p = 0; p < 4; ++p) {
                    var perm = new List<Vector3d>(pts);
                    for (int i = perm.Count - 1; i > 0; --i) {
                        int j = rng.Next(i + 1);
                        Vector3d tmp = perm[i]; perm[i] = perm[j]; perm[j] = tmp;
                    }
                    var hp = new ConvexHull3(perm) { MergeCoplanarFaces = merge };
                    Assert.True(hp.Compute());
                    AssertIdenticalHull(h, hp, checkOrigIndices: false, checkCalls: true);
                }
            }

            // SourceMesh path: smaller vertex IDs appear LATER in triangle order (tests origIdx tie-break on lex-min/max & apex).
            var mesh = new DMesh3();
            int[] lowIds = new int[baseCorners.Length];
            for (int i = 0; i < baseCorners.Length; ++i)
                lowIds[i] = mesh.AppendVertex(baseCorners[i]);
            var midIds = new List<int>();
            for (int i = 0; i < 70; ++i)
                midIds.Add(mesh.AppendVertex(new Vector3d(1 + (i % 3), 1 + ((i / 3) % 3), 1 + ((i / 9) % 3))));
            int[] highIds = new int[baseCorners.Length];
            for (int i = 0; i < baseCorners.Length; ++i)
                highIds[i] = mesh.AppendVertex(baseCorners[i]);

            // Reference highIds FIRST in triangles, then midIds, then lowIds LAST.
            for (int i = 0; i < baseCorners.Length; ++i)
                mesh.AppendTriangle(highIds[i], highIds[(i + 1) % baseCorners.Length], midIds[i]);
            for (int i = 0; i + 2 < midIds.Count; ++i)
                mesh.AppendTriangle(midIds[i], midIds[i + 1], midIds[i + 2]);
            for (int i = 0; i < baseCorners.Length; ++i)
                mesh.AppendTriangle(lowIds[i], lowIds[(i + 1) % baseCorners.Length], midIds[i]);

            var hm = new ConvexHull3(mesh) { MergeCoplanarFaces = true };
            Assert.True(hm.Compute());
            Assert.Equal(8, hm.HullVertices.Length);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hm.Result, true));
            for (int i = 0; i < hm.HullVertices.Length; ++i)
                Assert.True(hm.HullVertexIndices[i] < baseCorners.Length, $"expected smallest vid < 8, got {hm.HullVertexIndices[i]}");
        }

        [Fact]
        public void ZeroSort_DegenerateLargeClouds_Dim0_Dim1_Dim2_AndNearPlanarFallback()
        {
            // Dim 0 (> 64 identical points)
            var dim0 = Enumerable.Repeat(new Vector3d(3.5, -2.25, 1.0), 120).ToArray();
            var h0 = new ConvexHull3(dim0);
            Assert.False(h0.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, h0.Status);
            Assert.Equal(0, h0.Dimension);
            Assert.Equal(0, h0.Orient3dCalls);

            // Dim 1 (> 64 collinear points on a tilted 3D line with duplicates)
            var dim1 = new Vector3d[120];
            for (int i = 0; i < dim1.Length; ++i) {
                int t = (i * 17) % 41 - 20;
                dim1[i] = new Vector3d(1.0 + 2.0 * t, -3.0 + 5.0 * t, 4.0 - 7.0 * t);
            }
            var h1 = new ConvexHull3(dim1);
            Assert.False(h1.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, h1.Status);
            Assert.Equal(1, h1.Dimension);

            // Dim 2 (> 64 coplanar points on a tilted plane x + 2y + 3z = 5)
            var dim2 = new Vector3d[120];
            for (int i = 0; i < dim2.Length; ++i) {
                int u = (i % 12) - 6;
                int v = (i / 12) - 5;
                dim2[i] = new Vector3d(5.0 - 2.0 * u - 3.0 * v, u, v);
            }
            var h2 = new ConvexHull3(dim2);
            Assert.False(h2.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, h2.Status);
            Assert.Equal(2, h2.Dimension);

            // Near-planar 3D cloud (> 64): 119 coplanar points + 1 tiny offset point (2^-40)
            var nearPlanar = (Vector3d[])dim2.Clone();
            nearPlanar[73] = new Vector3d(nearPlanar[73].x, nearPlanar[73].y, nearPlanar[73].z + ExactPoint3.ScaleB(1.0, -40));
            var h3 = new ConvexHull3(nearPlanar);
            Assert.True(h3.Compute());
            Assert.Equal(3, h3.Dimension);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(h3.Result, true));
            Assert.True(h3.Volume > 0.0);
        }

        [Fact]
        public void ZeroSort_HardCases_GridsPrismsAndLargeEqualXRuns()
        {
            // 1. 40-gon prism (80 vertices, 42 facets including two 40-gons -> tests polyFacets rotation via map[lp[k]] and bucketSortFacets).
            var prism = new List<Vector3d>(80);
            var rng = new Random(99);
            for (int i = 0; i < 40; ++i) {
                double a = 2.0 * Math.PI * i / 40.0;
                double cx = Math.Cos(a), cy = Math.Sin(a);
                prism.Add(new Vector3d(cx, cy, -1.0));
                prism.Add(new Vector3d(cx, cy, 1.0));
            }
            // Shuffle so raw indices are far from canonical order.
            var prismShuffled = new List<Vector3d>(prism);
            for (int i = prismShuffled.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                Vector3d tmp = prismShuffled[i]; prismShuffled[i] = prismShuffled[j]; prismShuffled[j] = tmp;
            }
            var hp1 = new ConvexHull3(prism);
            var hp2 = new ConvexHull3(prismShuffled);
            Assert.True(hp1.Compute() && hp2.Compute());
            Assert.Equal(80, hp1.HullVertices.Length);
            Assert.Equal(42, hp1.HullFacets.Length);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hp1.Result, true));
            AssertIdenticalHull(hp1, hp2);
            // Every polygonal facet must start at its smallest compact vertex index.
            foreach (int[] f in hp1.HullFacets) {
                for (int k = 1; k < f.Length; ++k)
                    Assert.True(f[0] < f[k], "facet not rotated to smallest compact vertex");
            }

            // 2. Large equal-x runs (> 16 hull vertices with exact same x = 0, x = 1, x = -1) -> tests SortCompactVertices runLen == 2, <= 16, > 16.
            var cyl = new List<Vector3d>();
            for (int i = 0; i < 24; ++i) {
                double a = 2.0 * Math.PI * i / 24.0;
                cyl.Add(new Vector3d(-1.0, Math.Cos(a), Math.Sin(a)));
                cyl.Add(new Vector3d(0.0, 1.5 * Math.Cos(a), 1.5 * Math.Sin(a)));
                cyl.Add(new Vector3d(1.0, Math.Cos(a), Math.Sin(a)));
            }
            // Reverse order to force sorting inside every equal-x run.
            cyl.Reverse();
            var hc = new ConvexHull3(cyl);
            Assert.True(hc.Compute());
            Assert.Equal(72, hc.HullVertices.Length);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hc.Result, true));
            for (int i = 1; i < hc.HullVertices.Length; ++i) {
                Vector3d a = hc.HullVertices[i - 1], b = hc.HullVertices[i];
                int cmp = a.x.CompareTo(b.x);
                if (cmp == 0) cmp = a.y.CompareTo(b.y);
                if (cmp == 0) cmp = a.z.CompareTo(b.z);
                Assert.True(cmp < 0, "HullVertices not strictly sorted lexicographically");
            }

            // 3. 6x6x6 integer grid (N = 216 > 64) compared bit-identically against ComputeExactGrid.
            var grid = new List<Vector3d>(216);
            var intGrid = new List<ConvexHull3.ExactInt3>(216);
            for (int x = 0; x < 6; ++x)
                for (int y = 0; y < 6; ++y)
                    for (int z = 0; z < 6; ++z) {
                        grid.Add(new Vector3d(x, y, z));
                        intGrid.Add(new ConvexHull3.ExactInt3(x, y, z));
                    }
            var hg = new ConvexHull3(grid);
            Assert.True(hg.Compute());
            var eg = ConvexHull3.ComputeExactGrid(intGrid);
            Assert.Equal(ConvexHull3.HullStatus.Success, eg.Status);
            Assert.Equal(eg.Triangles, hg.HullTriangles);
            Assert.Equal(eg.Facets.Length, hg.HullFacets.Length);
            for (int i = 0; i < eg.Facets.Length; ++i)
                Assert.Equal(eg.Facets[i], hg.HullFacets[i]);
            Assert.Equal(125.0, hg.Volume);
        }

        [Fact]
        public void DeadFaceReuse_ExceedsThreshold_MatchesOracleAndPermutations()
        {
            // 700 points on a sphere -> ~1396 final faces and ~4000 face allocations, well above ReuseFaceThreshold = 512.
            List<Vector3d> pts = FibonacciSphere(700, 1.0);
            var h = new ConvexHull3(pts);
            Assert.True(h.Compute());
            Assert.Equal(700, h.HullVertices.Length);
            Assert.Equal(1396, h.HullTriangles.Length);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(h.Result, true));
            Assert.Equal(-1, h.PointLocation(Vector3d.Zero));
            Assert.Equal(0, h.PointLocation(pts[0]));
            Assert.Equal(1, h.PointLocation(pts[0] * 1.01));

            // Random permutation must be bit-identical including Orient3dCalls.
            var rng = new Random(2026);
            var perm = new List<Vector3d>(pts);
            for (int i = perm.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                Vector3d tmp = perm[i]; perm[i] = perm[j]; perm[j] = tmp;
            }
            var hp = new ConvexHull3(perm);
            Assert.True(hp.Compute());
            AssertIdenticalHull(h, hp, checkOrigIndices: false, checkCalls: true);
            Assert.Equal(h.Volume, hp.Volume);

            // Triangles and facets must be strictly lexicographically sorted.
            for (int i = 1; i < h.HullTriangles.Length; ++i) {
                Index3i a = h.HullTriangles[i - 1], b = h.HullTriangles[i];
                int cmp = a.a.CompareTo(b.a);
                if (cmp == 0) cmp = a.b.CompareTo(b.b);
                if (cmp == 0) cmp = a.c.CompareTo(b.c);
                Assert.True(cmp < 0, "HullTriangles not sorted");
            }

            // Exact integer 27x27 paraboloid (729 extreme vertices, zero libm): pins exact FIFO Orient3dCalls
            // across dead-face slot reuse so stale ActiveQueue entries with mismatched FaceGen cannot fire.
            var parab = new List<Vector3d>(729);
            for (int ix = -13; ix <= 13; ++ix)
                for (int iy = -13; iy <= 13; ++iy)
                    parab.Add(new Vector3d(ix, iy, ix * ix + iy * iy));
            var hParab = new ConvexHull3(parab);
            Assert.True(hParab.Compute());
            Assert.Equal(729, hParab.HullVertices.Length);
            Assert.Equal(1454, hParab.HullTriangles.Length);
            Assert.Equal(26253, hParab.Orient3dCalls);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hParab.Result, true));
        }

        [Fact]
        public void ZeroSort_SimilarityInvariance_AndExtremePow2BitIdentity()
        {
            // Mix of sphere points + coplanar box + duplicates (> 64 points).
            var pts = FibonacciSphere(120, 2.5);
            pts.Add(new Vector3d(3, 3, 3));
            pts.Add(new Vector3d(-3, 3, 3));
            pts.Add(new Vector3d(3, -3, 3));
            pts.Add(new Vector3d(-3, -3, 3));
            pts.Add(new Vector3d(3, 3, 3)); // duplicate

            var hRef = new ConvexHull3(pts);
            Assert.True(hRef.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hRef.Result, true));

            foreach (Similarity sim in Similarity.All()) {
                Vector3d[] xformed = pts.Select(p => sim.Apply(p)).ToArray();
                var hs = new ConvexHull3(xformed);
                Assert.True(hs.Compute(), "failed under similarity " + sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(hs.Result, true));
                if (sim.IsExact) {
                    Assert.Equal(hRef.HullTriangles, hs.HullTriangles);
                    Assert.Equal(hRef.HullVertexIndices, hs.HullVertexIndices);
                    Assert.Equal(hRef.Orient3dCalls, hs.Orient3dCalls);
                    Assert.Equal(hRef.HullFacets.Length, hs.HullFacets.Length);
                    for (int i = 0; i < hRef.HullFacets.Length; ++i)
                        Assert.Equal(hRef.HullFacets[i], hs.HullFacets[i]);
                    for (int i = 0; i < hRef.HullVertices.Length; ++i)
                        Assert.Equal(sim.Apply(hRef.HullVertices[i]), hs.HullVertices[i]);
                } else {
                    double expectedVol = hRef.Volume * sim.Scale * sim.Scale * sim.Scale;
                    Assert.True(Math.Abs(hs.Volume - expectedVol) <= 1e-6 * expectedVol,
                        $"volume mismatch under {sim.Name}: {hs.Volume} vs {expectedVol}");
                }
            }

            // Extreme 2^k scales including subnormal range (k = -1050) and near-overflow (k = +500).
            foreach (int k in new[] { -500, 500 }) {
                Vector3d[] scaled = pts.Select(p => new Vector3d(
                    ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k), ExactPoint3.ScaleB(p.z, k))).ToArray();
                var hk = new ConvexHull3(scaled);
                Assert.True(hk.Compute());
                Assert.Equal(hRef.HullTriangles, hk.HullTriangles);
                Assert.Equal(hRef.HullVertexIndices, hk.HullVertexIndices);
                Assert.Equal(hRef.Orient3dCalls, hk.Orient3dCalls);
                for (int i = 0; i < hRef.HullVertices.Length; ++i) {
                    Vector3d ev = new Vector3d(
                        ExactPoint3.ScaleB(hRef.HullVertices[i].x, k),
                        ExactPoint3.ScaleB(hRef.HullVertices[i].y, k),
                        ExactPoint3.ScaleB(hRef.HullVertices[i].z, k));
                    Assert.Equal(ev, hk.HullVertices[i]);
                }
            }

            // Subnormal + huge double.MaxValue / 8 coordinate sanity (must not false-positive as non-finite).
            var huge = pts.Select(p => p * ExactPoint3.ScaleB(1.0, 1000)).ToArray();
            var hHuge = new ConvexHull3(huge) { BuildMesh = false };
            Assert.True(hHuge.Compute());
            Assert.Equal(hRef.HullTriangles, hHuge.HullTriangles);

            var tiny = pts.Select(p => p * ExactPoint3.ScaleB(1.0, -1040)).ToArray();
            var hTiny = new ConvexHull3(tiny) { BuildMesh = false };
            Assert.True(hTiny.Compute());
            Assert.Equal(3, hTiny.Dimension);
        }

        [Fact]
        public void ZeroSort_Reuse_Budgets_AndNonFiniteDetection()
        {
            List<Vector3d> cloud200 = FibonacciSphere(200, 1.0);
            List<Vector3d> cloud20 = FibonacciSphere(20, 1.0);
            List<Vector3d> cloud650 = FibonacciSphere(650, 1.0);

            // Reuse one instance across unsorted, pre-sorted, slot-reused, degenerate, and back to unsorted.
            var hull = new ConvexHull3(cloud200);
            Assert.True(hull.Compute());
            var firstSnap = new ConvexHull3(cloud200);
            Assert.True(firstSnap.Compute());
            AssertIdenticalHull(firstSnap, hull, checkOrigIndices: true, checkCalls: true);

            hull.Points = cloud20;
            Assert.True(hull.Compute());
            Assert.Equal(20, hull.HullVertices.Length);

            hull.Points = cloud650;
            Assert.True(hull.Compute());
            Assert.Equal(650, hull.HullVertices.Length);

            hull.Points = Enumerable.Repeat(Vector3d.One, 80).ToList();
            Assert.False(hull.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, hull.Status);
            Assert.Empty(hull.HullFacets);

            hull.Points = cloud200;
            Assert.True(hull.Compute());
            AssertIdenticalHull(firstSnap, hull, checkOrigIndices: true, checkCalls: true);

            // Exact MaxOrient3dCalls budget K vs K - 1 on N > 64.
            long kExact = hull.Orient3dCalls;
            var hOk = new ConvexHull3(cloud200) { MaxOrient3dCalls = kExact, BuildMesh = false };
            Assert.True(hOk.Compute());
            var hFail = new ConvexHull3(cloud200) { MaxOrient3dCalls = kExact - 1, BuildMesh = false };
            Assert.False(hFail.Compute());
            Assert.Equal(ConvexHull3.HullStatus.BudgetExceeded, hFail.Status);

            // Branchless finCheck across Vector3d[], List<Vector3d>, custom IReadOnlyList<Vector3d>, and unreferenced mesh vertices.
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                foreach (int badIdx in new[] { 0, 37, 99 }) {
                    Vector3d[] arr = FibonacciSphere(100, 1.0).ToArray();
                    arr[badIdx] = new Vector3d(arr[badIdx].x, bad, arr[badIdx].z);

                    var ha = new ConvexHull3(arr);
                    Assert.False(ha.Compute());
                    Assert.Equal(ConvexHull3.HullStatus.InvalidInput, ha.Status);
                    Assert.Contains("point " + badIdx, ha.Error);

                    var hl = new ConvexHull3(new List<Vector3d>(arr));
                    Assert.False(hl.Compute());
                    Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hl.Status);
                    Assert.Contains("point " + badIdx, hl.Error);

                    var hw = new ConvexHull3(new ReadOnlyPointWrapper(arr));
                    Assert.False(hw.Compute());
                    Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hw.Status);
                    Assert.Contains("point " + badIdx, hw.Error);
                }

                // Unreferenced mesh vertex with non-finite coordinate must still fail with exact vid.
                DMesh3 box = new TrivialBox3Generator().Generate().MakeDMesh();
                int badVid = box.AppendVertex(new Vector3d(1.0, 2.0, bad));
                var hm = new ConvexHull3(box);
                Assert.False(hm.Compute());
                Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hm.Status);
                Assert.Contains("mesh vertex " + badVid, hm.Error);
            }
        }

        [Fact]
        public void LazyHullFacets_DefersAllocation_IsMutationIsolated_ThreadSafe_AndResets()
        {
            List<Vector3d> pts = FibonacciSphere(600, 1.0);
            var hull = new ConvexHull3(pts) { BuildMesh = false };
            Assert.True(hull.Compute());

            // PointLocation works before materializing HullFacets and agrees after.
            int locIn = hull.PointLocation(Vector3d.Zero);
            int locOn = hull.PointLocation(pts[0]);
            int locOut = hull.PointLocation(pts[0] * 1.1);
            Assert.Equal(-1, locIn);
            Assert.Equal(0, locOn);
            Assert.Equal(1, locOut);

            // Mutating caller's HullTriangles must not corrupt PointLocation or lazily materialized HullFacets.
            Index3i saved0 = hull.HullTriangles[0];
            hull.HullTriangles[0] = new Index3i(0, 0, 0);
            Assert.Equal(-1, hull.PointLocation(Vector3d.Zero));
            Assert.Equal(0, hull.PointLocation(pts[0]));
            Assert.Equal(1, hull.PointLocation(pts[0] * 1.1));

#if NET
            long before1 = GC.GetAllocatedBytesForCurrentThread();
            int[][] facets1 = hull.HullFacets;
            long alloc1 = GC.GetAllocatedBytesForCurrentThread() - before1;
            long before2 = GC.GetAllocatedBytesForCurrentThread();
            int[][] facets2 = hull.HullFacets;
            long alloc2 = GC.GetAllocatedBytesForCurrentThread() - before2;
            Assert.True(alloc1 > 20_000, $"expected lazy HullFacets allocation on first read, got {alloc1} bytes");
            Assert.Equal(0, alloc2);
            Assert.Same(facets1, facets2);
#else
            int[][] facets1 = hull.HullFacets;
            int[][] facets2 = hull.HullFacets;
            Assert.Same(facets1, facets2);
#endif
            Assert.Equal(new[] { saved0.a, saved0.b, saved0.c }, facets1[0]);
            Assert.Equal(hull.HullTriangles.Length, facets1.Length);

            // Concurrent first reads all receive the exact same array instance.
            for (int round = 0; round < 6; ++round) {
                var ch = new ConvexHull3(pts) { BuildMesh = false };
                Assert.True(ch.Compute());
                var reads = new int[8][][];
                Parallel.For(0, reads.Length, i => reads[i] = ch.HullFacets);
                for (int i = 1; i < reads.Length; ++i)
                    Assert.Same(reads[0], reads[i]);
                Assert.Equal(ch.HullTriangles.Length, reads[0].Length);
            }

            // Reusing instance for a quad-faceted cube replaces cached triangle facets with 6 quad facets.
            hull.Points = new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(0, 1, 1), new Vector3d(1, 1, 1)
            };
            Assert.True(hull.Compute());
            Assert.Equal(6, hull.HullFacets.Length);
            Assert.All(hull.HullFacets, f => Assert.Equal(4, f.Length));
            Assert.Equal(-1, hull.PointLocation(new Vector3d(0.5, 0.5, 0.5)));
            Assert.Equal(0, hull.PointLocation(new Vector3d(0.5, 0.5, 0.0)));
            Assert.Equal(1, hull.PointLocation(new Vector3d(1.5, 0.5, 0.5)));
        }
    }
}
