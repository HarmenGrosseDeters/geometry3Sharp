// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bit-identity, invalidation, build-strategy, invariance, and concurrency tests for
    /// DMeshAABBTree3.UseFlatNearest (#3369 experiment, off by default).
    /// </summary>
    public class FlatNearestTriangleTests
    {
        static DMesh3 MakeDeformedSphere(int divs = 16)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 2.0, EdgeVertices = divs }.Generate().MakeDMesh();
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, p * (1.0 + 0.15 * Math.Sin(3.0 * p.x) * Math.Cos(2.0 * p.y)));
            }
            return m;
        }

        [Fact]
        public void DefaultSwitchIsOff()
        {
            Assert.False(DMeshAABBTree3.UseFlatNearestDefault);
            DMesh3 m = MakeDeformedSphere(6);
            var tree = new DMeshAABBTree3(m, true);
            Assert.False(tree.UseFlatNearest);
            Assert.Equal(0, tree.FlatNearestMemoryBytes);
        }

        [Theory]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMidpoint)]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMedian)]
        [InlineData(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings)]
        public void BitIdenticalAcrossStrategiesFiltersAndLimits(DMeshAABBTree3.BuildStrategy strategy)
        {
            DMesh3 m = MakeDeformedSphere(12);
            var treeRef = new DMeshAABBTree3(m, false);
            treeRef.Build(strategy);
            var treeFlat = new DMeshAABBTree3(m, false) { UseFlatNearest = true };
            treeFlat.Build(strategy);

            var rng = new Random(12345 + (int)strategy);
            AxisAlignedBox3d box = m.CachedBounds;
            var pts = new Vector3d[600];
            for (int i = 0; i < 200; ++i) {
                Vector3d v = m.GetVertex(rng.Next(m.MaxVertexID));
                pts[i] = v + 0.05 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
            }
            for (int i = 200; i < 400; ++i) {
                pts[i] = new Vector3d(
                    box.Min.x + rng.NextDouble() * box.Width,
                    box.Min.y + rng.NextDouble() * box.Height,
                    box.Min.z + rng.NextDouble() * box.Depth);
            }
            for (int i = 400; i < 590; ++i) {
                pts[i] = box.Center + 6.0 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
            }
            // Edge cases: exact vertex, exact centroid, exact midpoint, zero, NaN, Infinity
            pts[590] = m.GetVertex(0);
            pts[591] = m.GetTriCentroid(0);
            pts[592] = Vector3d.Zero;
            pts[593] = new Vector3d(double.NaN, 0, 0);
            pts[594] = new Vector3d(double.PositiveInfinity, 1, 2);
            pts[595] = new Vector3d(double.NegativeInfinity, 0, 0);
            pts[596] = new Vector3d(1e100, -1e100, 1e100);
            pts[597] = m.GetVertex(m.MaxVertexID - 1);
            pts[598] = m.GetTriCentroid(m.MaxTriangleID - 1);
            pts[599] = 0.5 * (m.GetVertex(0) + m.GetVertex(1));

            double[] maxDists = { double.MaxValue, 0.5, 0.01, 0.0, -1.0 };
            foreach (double maxDist in maxDists) {
                foreach (Vector3d p in pts) {
                    int t1 = treeRef.FindNearestTriangle(p, out double d1, maxDist);
                    int t2 = treeFlat.FindNearestTriangle(p, out double d2, maxDist);
                    Assert.Equal(t1, t2);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(d1), BitConverter.DoubleToInt64Bits(d2));
                    Assert.Equal(treeRef.FindNearestTriangle(p, maxDist), treeFlat.FindNearestTriangle(p, maxDist));
                }
            }

            // Filtered queries
            Func<int, bool> filter = tid => (tid & 3) == 0;
            treeRef.TriangleFilterF = filter;
            treeFlat.TriangleFilterF = filter;
            foreach (Vector3d p in pts.Take(200)) {
                int t1 = treeRef.FindNearestTriangle(p, out double d1);
                int t2 = treeFlat.FindNearestTriangle(p, out double d2);
                Assert.Equal(t1, t2);
                Assert.Equal(BitConverter.DoubleToInt64Bits(d1), BitConverter.DoubleToInt64Bits(d2));
            }
            Assert.True(treeFlat.FlatNearestMemoryBytes > 0);
        }

        [Fact]
        public void DetectsModifiedMeshAndRebuildsCleanly()
        {
            DMesh3 m = MakeDeformedSphere(8);
            var tree = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            Vector3d probe = new Vector3d(2.1, 0.0, 0.0);

            // Single query stays below lazy threshold: 0 flat bytes allocated.
            int beforeTid = tree.FindNearestTriangle(probe, out double beforeD);
            Assert.NotEqual(DMesh3.InvalidID, beforeTid);
            Assert.Equal(0, tree.FlatNearestMemoryBytes);

            // Crossing threshold builds flat arrays once.
            int thresh = tree.FlatNearestBuildThreshold;
            for (int i = 1; i < thresh; ++i)
                tree.FindNearestTriangle(probe, out _);
            Assert.True(tree.FlatNearestMemoryBytes > 0);
            Assert.Equal(1, tree.FlatNearestBuildCount);

            // Mutate mesh without rebuilding -> must throw just like default path
            m.SetVertex(0, m.GetVertex(0) + new Vector3d(100.0, 0, 0));
            Assert.Throws<Exception>(() => tree.FindNearestTriangle(probe));
            Assert.Throws<Exception>(() => tree.FindNearestTriangle(probe, out _));

            // Rebuild -> flat arrays and query counter must reset
            tree.Build();
            Assert.Equal(0, tree.FlatNearestMemoryBytes);
            Assert.Equal(0, tree.FlatNearestQueryCount);

            var treeRef = new DMeshAABBTree3(m, true);
            tree.EnsureFlatNearestBuilt();
            Assert.True(tree.FlatNearestMemoryBytes > 0);
            Assert.Equal(2, tree.FlatNearestBuildCount);

            Vector3d nearMoved = m.GetVertex(0) + new Vector3d(0.01, 0, 0);
            int flatTid = tree.FindNearestTriangle(nearMoved, out double flatD);
            int refTid = treeRef.FindNearestTriangle(nearMoved, out double refD);
            Assert.Equal(refTid, flatTid);
            Assert.Equal(BitConverter.DoubleToInt64Bits(refD), BitConverter.DoubleToInt64Bits(flatD));

            // Rebuild with a different strategy on unchanged ShapeTimestamp must also refresh flat cache
            tree.Build(DMeshAABBTree3.BuildStrategy.TopDownMedian);
            treeRef.Build(DMeshAABBTree3.BuildStrategy.TopDownMedian);
            tree.EnsureFlatNearestBuilt();
            int flatMed = tree.FindNearestTriangle(probe, out double flatMedD);
            int refMed = treeRef.FindNearestTriangle(probe, out double refMedD);
            Assert.Equal(refMed, flatMed);
            Assert.Equal(BitConverter.DoubleToInt64Bits(refMedD), BitConverter.DoubleToInt64Bits(flatMedD));
        }

        [Fact]
        public void LazyThresholdPreventsBuildOnShortRunsAndBuildsOnceUnderConcurrency()
        {
            DMesh3 m = MakeDeformedSphere(10);
            var treeRef = new DMeshAABBTree3(m, true);
            var treeFlat = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            int thresh = treeFlat.FlatNearestBuildThreshold;
            Assert.Equal(256 + (m.TriangleCount >> 1), thresh);

            // Exact threshold boundary: thresh - 1 queries do not allocate flat arrays
            Vector3d p0 = new Vector3d(1.1, -0.5, 0.7);
            int refTid0 = treeRef.FindNearestTriangle(p0, out double refD0);
            for (int i = 0; i < thresh - 1; ++i) {
                int tid = treeFlat.FindNearestTriangle(p0, out double d);
                Assert.Equal(refTid0, tid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(refD0), BitConverter.DoubleToInt64Bits(d));
            }
            Assert.Equal(0, treeFlat.FlatNearestMemoryBytes);
            Assert.Equal(0, treeFlat.FlatNearestBuildCount);

            // Next query crosses threshold and triggers a single build (boxes-only: 56 B/box + 4 B/tri)
            int crossTid = treeFlat.FindNearestTriangle(p0, out double crossD);
            Assert.Equal(refTid0, crossTid);
            Assert.Equal(BitConverter.DoubleToInt64Bits(refD0), BitConverter.DoubleToInt64Bits(crossD));
            Assert.Equal((long)treeFlat.FlatNearestBoxCount * 56L + (long)treeFlat.FlatNearestTriCount * 4L,
                treeFlat.FlatNearestMemoryBytes);
            Assert.Equal(1, treeFlat.FlatNearestBuildCount);

            // Multi-threaded race across threshold from a fresh tree
            var raceTree = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            int totalQueries = thresh * 8;
            var rng = new Random(99);
            var queries = Enumerable.Range(0, totalQueries)
                .Select(_ => new Vector3d(rng.NextDouble() * 6 - 3, rng.NextDouble() * 6 - 3, rng.NextDouble() * 6 - 3))
                .ToArray();
            var expectedTid = new int[totalQueries];
            var expectedBits = new long[totalQueries];
            for (int i = 0; i < totalQueries; ++i) {
                expectedTid[i] = treeRef.FindNearestTriangle(queries[i], out double d);
                expectedBits[i] = BitConverter.DoubleToInt64Bits(d);
            }
            var gotTid = new int[totalQueries];
            var gotBits = new long[totalQueries];
            Parallel.For(0, totalQueries, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => {
                gotTid[i] = raceTree.FindNearestTriangle(queries[i], out double d);
                gotBits[i] = BitConverter.DoubleToInt64Bits(d);
            });
            Assert.Equal(expectedTid, gotTid);
            Assert.Equal(expectedBits, gotBits);
            Assert.True(raceTree.FlatNearestMemoryBytes > 0);
            Assert.Equal(1, raceTree.FlatNearestBuildCount);
        }

        [Fact]
        public void BitIdenticalOnTiesDegenerateTrianglesEmptyMeshAndSimilarity()
        {
            // Empty mesh stays 0 bytes even after > threshold queries
            var empty = new DMesh3();
            var emptyTree = new DMeshAABBTree3(empty, true) { UseFlatNearest = true };
            for (int i = 0; i < 300; ++i) {
                Assert.Equal(DMesh3.InvalidID, emptyTree.FindNearestTriangle(Vector3d.Zero, out double dEmpty));
                Assert.Equal(double.MaxValue, dEmpty);
            }
            Assert.Equal(0, emptyTree.FlatNearestMemoryBytes);

            // Exact ties (symmetric cube) + degenerate triangles (collinear & coincident corners)
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(-1, -1, -1));
            int v1 = m.AppendVertex(new Vector3d(1, -1, -1));
            int v2 = m.AppendVertex(new Vector3d(1, 1, -1));
            int v3 = m.AppendVertex(new Vector3d(-1, 1, -1));
            int v4 = m.AppendVertex(new Vector3d(-1, -1, 1));
            int v5 = m.AppendVertex(new Vector3d(1, -1, 1));
            int v6 = m.AppendVertex(new Vector3d(1, 1, 1));
            int v7 = m.AppendVertex(new Vector3d(-1, 1, 1));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            // Collinear zero-area triangle and point-degenerate triangle
            int d0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int d1 = m.AppendVertex(new Vector3d(0.5, 0, 0));
            int d2 = m.AppendVertex(new Vector3d(1.0, 0, 0));
            m.AppendTriangle(d0, d1, d2);
            int p0 = m.AppendVertex(new Vector3d(0, 2, 0));
            int p1 = m.AppendVertex(new Vector3d(0, 2, 0));
            int p2 = m.AppendVertex(new Vector3d(0, 2, 0));
            m.AppendTriangle(p0, p1, p2);

            var treeRef = new DMeshAABBTree3(m, true);
            var treeFlat = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            treeFlat.EnsureFlatNearestBuilt();

            Vector3d[] tiePoints = {
                Vector3d.Zero,
                new Vector3d(0, 0, -1), new Vector3d(0, 0, 1),
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0.5, 0, 0), new Vector3d(0, 2, 0),
                new Vector3d(2, 2, 2), new Vector3d(-2, -2, -2),
                new Vector3d(1, 1, 1), new Vector3d(-1, 1, -1),
            };
            foreach (Vector3d pt in tiePoints) {
                int rTid = treeRef.FindNearestTriangle(pt, out double rD);
                int fTid = treeFlat.FindNearestTriangle(pt, out double fD);
                Assert.Equal(rTid, fTid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rD), BitConverter.DoubleToInt64Bits(fD));
            }

            // Similarity.All invariance (with flat arrays explicitly built so flat traversal is exercised on every transform)
            DMesh3 sphere = MakeDeformedSphere(10);
            var baseFlat = new DMeshAABBTree3(sphere, true) { UseFlatNearest = true };
            baseFlat.EnsureFlatNearestBuilt();
            Vector3d q0 = new Vector3d(1.7, -0.8, 2.3);
            int baseTid = baseFlat.FindNearestTriangle(q0, out double baseDsq);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 tm = Invariance.Transformed(sphere, s);
                Vector3d tq = s.Apply(q0);
                var tr = new DMeshAABBTree3(tm, true);
                var tf = new DMeshAABBTree3(tm, true) { UseFlatNearest = true };
                tf.EnsureFlatNearestBuilt();
                int tidR = tr.FindNearestTriangle(tq, out double dR);
                int tidF = tf.FindNearestTriangle(tq, out double dF);
                Assert.Equal(tidR, tidF);
                Assert.Equal(BitConverter.DoubleToInt64Bits(dR), BitConverter.DoubleToInt64Bits(dF));
                if (s.IsExact) {
                    Assert.Equal(baseTid, tidF);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseDsq * s.Scale * s.Scale), BitConverter.DoubleToInt64Bits(dF));
                }
            }
        }

        [Fact]
        public void DeepTree_ExceedsStackCapacity_BuildOverflowAndQueryRecursionFallback_BitIdentical()
        {
            // Exponentially spaced triangles (factor 2) force TopDownMidpoint to peel off one triangle per split,
            // creating a tree deeper than both the build stack (256) and the query stack (128).
            // Corners sized like the position make boxes overlap across levels so far-child visits after the
            // query recursion fallback actually contain the nearest triangle for many queries.
            const int nTris = 650;
            foreach (double sign in new[] { 1.0, -1.0 }) {
                var rng = new Random(sign > 0 ? 20261227 : 20261228);
                var m = new DMesh3();
                for (int k = 0; k < nTris; ++k) {
                    double scale = Math.Pow(2.0, k - 300);
                    Vector3d c = new Vector3d(sign * scale, 0.0, 0.0);
                    Vector3d a = c + (2.0 * scale) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    Vector3d b = c + (2.0 * scale) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    Vector3d d = c + (2.0 * scale) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    int va = m.AppendVertex(a);
                    int vb = m.AppendVertex(b);
                    int vd = m.AppendVertex(d);
                    m.AppendTriangle(va, vb, vd);
                }

                var treeRef = new DMeshAABBTree3(m, false) { TopDownLeafMaxTriCount = 1 };
                treeRef.Build(DMeshAABBTree3.BuildStrategy.TopDownMidpoint);

                var treeFlat = new DMeshAABBTree3(m, false) { TopDownLeafMaxTriCount = 1, UseFlatNearest = true };
                treeFlat.Build(DMeshAABBTree3.BuildStrategy.TopDownMidpoint);
                treeFlat.EnsureFlatNearestBuilt();
                Assert.True(treeFlat.FlatNearestBoxCount > 600);

                // Queries across every scale, heavily sampling near the deep end where sp >= 128.
                var queries = new List<Vector3d>();
                for (int k = 0; k < nTris; ++k) {
                    double scale = Math.Pow(2.0, k - 300);
                    queries.Add(new Vector3d(
                        sign * scale * (rng.NextDouble() * 2.0 - 0.5),
                        scale * (rng.NextDouble() * 2.0 - 1.0),
                        scale * (rng.NextDouble() * 2.0 - 1.0)));
                }
                queries.Add(Vector3d.Zero);

                // Unfiltered queries
                foreach (Vector3d q in queries) {
                    int rTid = treeRef.FindNearestTriangle(q, out double rD);
                    int fTid = treeFlat.FindNearestTriangle(q, out double fD);
                    Assert.Equal(rTid, fTid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rD), BitConverter.DoubleToInt64Bits(fD));
                }

                // Filtered queries (forces deeper descent and far-child checks after recursion fallback)
                Func<int, bool> filter = (tid) => (tid % 5) == 0;
                treeRef.TriangleFilterF = filter;
                treeFlat.TriangleFilterF = filter;
                foreach (Vector3d q in queries) {
                    int rTid = treeRef.FindNearestTriangle(q, out double rD);
                    int fTid = treeFlat.FindNearestTriangle(q, out double fD);
                    Assert.Equal(rTid, fTid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rD), BitConverter.DoubleToInt64Bits(fD));
                }
            }
        }
    }
}
