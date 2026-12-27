// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bit-identity, filter, tie, degenerate, empty-mesh, modified-mesh, concurrency, and invariance tests
    /// for Step 3 flat-array paths: FindTriangleWithin, FindNearestTriangleByClosestPoint, FindNearestVertex (#3369).
    /// </summary>
    public class FlatNearestStep3Tests
    {
        static DMesh3 MakeDeformedSphere(int divs = 12)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 2.0, EdgeVertices = divs }.Generate().MakeDMesh();
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, p * (1.0 + 0.15 * Math.Sin(3.0 * p.x) * Math.Cos(2.0 * p.y)));
            }
            return m;
        }

        static DMesh3 MakeCubeWithDegenerates()
        {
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
            // Collinear zero-area triangle + point-degenerate triangle
            int d0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int d1 = m.AppendVertex(new Vector3d(0.5, 0, 0));
            int d2 = m.AppendVertex(new Vector3d(1.0, 0, 0));
            m.AppendTriangle(d0, d1, d2);
            int p0 = m.AppendVertex(new Vector3d(0, 2, 0));
            int p1 = m.AppendVertex(new Vector3d(0, 2, 0));
            int p2 = m.AppendVertex(new Vector3d(0, 2, 0));
            m.AppendTriangle(p0, p1, p2);
            return m;
        }

        [Theory]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMidpoint)]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMedian)]
        [InlineData(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings)]
        public void BitIdenticalAcrossStrategiesFiltersAndEdgeCases(DMeshAABBTree3.BuildStrategy strategy)
        {
            DMesh3 m = MakeDeformedSphere(12);
            var treeRef = new DMeshAABBTree3(m, false);
            treeRef.Build(strategy);
            var treeFlat = new DMeshAABBTree3(m, false) { UseFlatNearest = true };
            treeFlat.Build(strategy);
            treeFlat.EnsureFlatNearestBuilt();

            var rng = new Random(54321 + (int)strategy);
            AxisAlignedBox3d box = m.CachedBounds;
            var pts = new Vector3d[410];
            for (int i = 0; i < 150; ++i)
                pts[i] = m.GetVertex(rng.Next(m.MaxVertexID)) + 0.08 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
            for (int i = 150; i < 300; ++i)
                pts[i] = new Vector3d(box.Min.x + rng.NextDouble() * box.Width, box.Min.y + rng.NextDouble() * box.Height, box.Min.z + rng.NextDouble() * box.Depth);
            for (int i = 300; i < 400; ++i)
                pts[i] = box.Center + 6.0 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
            pts[400] = m.GetVertex(0);
            pts[401] = m.GetTriCentroid(0);
            pts[402] = Vector3d.Zero;
            pts[403] = new Vector3d(double.NaN, 0, 0);
            pts[404] = new Vector3d(double.PositiveInfinity, 1, 2);
            pts[405] = new Vector3d(double.NegativeInfinity, 0, 0);
            pts[406] = new Vector3d(1e100, -1e100, 1e100);
            pts[407] = m.GetVertex(m.MaxVertexID - 1);
            pts[408] = m.GetTriCentroid(m.MaxTriangleID - 1);
            pts[409] = 0.5 * (m.GetVertex(0) + m.GetVertex(1));

            double[] stops = { 0.0, 0.02, 0.25, 2.0, -1.0 };
            double[] maxDists = { double.MaxValue, 0.5, 0.02, 0.0, -1.0 };

            foreach (Vector3d p in pts) {
                // FindTriangleWithin
                foreach (double stop in stops) {
                    double rSqr = double.MaxValue, fSqr = double.MaxValue;
                    bool rHit = treeRef.FindTriangleWithin(p, stop, ref rSqr, out int rTid);
                    bool fHit = treeFlat.FindTriangleWithin(p, stop, ref fSqr, out int fTid);
                    Assert.Equal(rHit, fHit);
                    Assert.Equal(rTid, fTid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rSqr), BitConverter.DoubleToInt64Bits(fSqr));
                }
                // FindNearestTriangleByClosestPoint
                int rcTid = treeRef.FindNearestTriangleByClosestPoint(p, out double rcDist);
                int fcTid = treeFlat.FindNearestTriangleByClosestPoint(p, out double fcDist);
                Assert.Equal(rcTid, fcTid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rcDist), BitConverter.DoubleToInt64Bits(fcDist));

                // FindNearestVertex
                foreach (double md in maxDists) {
                    Assert.Equal(treeRef.FindNearestVertex(p, md), treeFlat.FindNearestVertex(p, md));
                }
            }

            // Filtered queries (TriangleFilterF applies to ByClosestPoint and NearestVertex; ignored by FindTriangleWithin)
            Func<int, bool> filter = tid => (tid & 3) == 1;
            treeRef.TriangleFilterF = filter;
            treeFlat.TriangleFilterF = filter;
            foreach (Vector3d p in pts.Take(200)) {
                double rSqr = double.MaxValue, fSqr = double.MaxValue;
                bool rHit = treeRef.FindTriangleWithin(p, 0.2, ref rSqr, out int rTid);
                bool fHit = treeFlat.FindTriangleWithin(p, 0.2, ref fSqr, out int fTid);
                Assert.Equal(rHit, fHit);
                Assert.Equal(rTid, fTid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rSqr), BitConverter.DoubleToInt64Bits(fSqr));

                int rcTid = treeRef.FindNearestTriangleByClosestPoint(p, out double rcDist);
                int fcTid = treeFlat.FindNearestTriangleByClosestPoint(p, out double fcDist);
                Assert.Equal(rcTid, fcTid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rcDist), BitConverter.DoubleToInt64Bits(fcDist));

                Assert.Equal(treeRef.FindNearestVertex(p), treeFlat.FindNearestVertex(p));
                Assert.Equal(treeRef.FindNearestVertex(p, 0.5), treeFlat.FindNearestVertex(p, 0.5));
            }
        }

        [Fact]
        public void BitIdenticalOnTiesDegeneratesEmptyAndModifiedMesh()
        {
            // Empty mesh
            var empty = new DMesh3();
            var emptyRef = new DMeshAABBTree3(empty, true);
            var emptyFlat = new DMeshAABBTree3(empty, true) { UseFlatNearest = true };
            double rSqr = double.MaxValue, fSqr = double.MaxValue;
            Assert.Equal(emptyRef.FindTriangleWithin(Vector3d.Zero, 1.0, ref rSqr, out int rW),
                         emptyFlat.FindTriangleWithin(Vector3d.Zero, 1.0, ref fSqr, out int fW));
            Assert.Equal(rW, fW);
            Assert.Equal(emptyRef.FindNearestTriangleByClosestPoint(Vector3d.Zero, out double rCD),
                         emptyFlat.FindNearestTriangleByClosestPoint(Vector3d.Zero, out double fCD));
            Assert.Equal(BitConverter.DoubleToInt64Bits(rCD), BitConverter.DoubleToInt64Bits(fCD));
            Assert.Equal(emptyRef.FindNearestVertex(Vector3d.Zero), emptyFlat.FindNearestVertex(Vector3d.Zero));
            Assert.Equal(0, emptyFlat.FlatNearestMemoryBytes);

            // Ties + degenerate triangles
            DMesh3 cube = MakeCubeWithDegenerates();
            var cRef = new DMeshAABBTree3(cube, true);
            var cFlat = new DMeshAABBTree3(cube, true) { UseFlatNearest = true };
            cFlat.EnsureFlatNearestBuilt();
            Vector3d[] probes = {
                Vector3d.Zero,
                new Vector3d(0, 0, -1), new Vector3d(0, 0, 1),
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0.5, 0, 0), new Vector3d(0, 2, 0),
                new Vector3d(1, 1, 1), new Vector3d(-1, 1, -1),
                new Vector3d(2, 2, 2),
            };
            foreach (Vector3d p in probes) {
                double rs = double.MaxValue, fs = double.MaxValue;
                Assert.Equal(cRef.FindTriangleWithin(p, 0.5, ref rs, out int rt), cFlat.FindTriangleWithin(p, 0.5, ref fs, out int ft));
                Assert.Equal(rt, ft);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rs), BitConverter.DoubleToInt64Bits(fs));

                int rct = cRef.FindNearestTriangleByClosestPoint(p, out double rcd);
                int fct = cFlat.FindNearestTriangleByClosestPoint(p, out double fcd);
                Assert.Equal(rct, fct);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rcd), BitConverter.DoubleToInt64Bits(fcd));

                Assert.Equal(cRef.FindNearestVertex(p), cFlat.FindNearestVertex(p));
            }

            // Modified mesh after Build() -> must throw for all three methods
            cube.SetVertex(0, cube.GetVertex(0) + new Vector3d(10, 0, 0));
            Assert.Throws<Exception>(() => { double s = double.MaxValue; cFlat.FindTriangleWithin(Vector3d.Zero, 1.0, ref s, out _); });
            Assert.Throws<Exception>(() => cFlat.FindNearestTriangleByClosestPoint(Vector3d.Zero, out _));
            Assert.Throws<Exception>(() => cFlat.FindNearestVertex(Vector3d.Zero));

            // Rebuild -> matches fresh reference
            cFlat.Build();
            cRef.Build();
            cFlat.EnsureFlatNearestBuilt();
            foreach (Vector3d p in probes) {
                Assert.Equal(cRef.FindNearestTriangleByClosestPoint(p, out double d1), cFlat.FindNearestTriangleByClosestPoint(p, out double d2));
                Assert.Equal(BitConverter.DoubleToInt64Bits(d1), BitConverter.DoubleToInt64Bits(d2));
                Assert.Equal(cRef.FindNearestVertex(p), cFlat.FindNearestVertex(p));
            }
        }

        [Fact]
        public void ConcurrentLazyTriggerAndHausdorffBitIdentity()
        {
            DMesh3 m = MakeDeformedSphere(10);
            var treeRef = new DMeshAABBTree3(m, true);
            var treeFlat = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            int n = treeFlat.FlatNearestBuildThreshold * 6;
            var rng = new Random(777);
            var qs = Enumerable.Range(0, n)
                .Select(_ => new Vector3d(rng.NextDouble() * 5 - 2.5, rng.NextDouble() * 5 - 2.5, rng.NextDouble() * 5 - 2.5))
                .ToArray();

            var expV = new int[n];
            var expCT = new int[n];
            var expCD = new long[n];
            for (int i = 0; i < n; ++i) {
                expV[i] = treeRef.FindNearestVertex(qs[i]);
                expCT[i] = treeRef.FindNearestTriangleByClosestPoint(qs[i], out double d);
                expCD[i] = BitConverter.DoubleToInt64Bits(d);
            }
            var gotV = new int[n];
            var gotCT = new int[n];
            var gotCD = new long[n];
            Parallel.For(0, n, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => {
                gotV[i] = treeFlat.FindNearestVertex(qs[i]);
                gotCT[i] = treeFlat.FindNearestTriangleByClosestPoint(qs[i], out double d);
                gotCD[i] = BitConverter.DoubleToInt64Bits(d);
            });
            Assert.Equal(expV, gotV);
            Assert.Equal(expCT, gotCT);
            Assert.Equal(expCD, gotCD);
            Assert.Equal(1, treeFlat.FlatNearestBuildCount);

            // Real user: MeshHausdorffDistance bit-identical with UseFlatNearestDefault
            DMesh3 m2 = new DMesh3(m, false, MeshComponents.None);
            foreach (int vid in m2.VertexIndices()) {
                Vector3d p = m2.GetVertex(vid);
                m2.SetVertex(vid, p + new Vector3d(0.03 * Math.Sin(p.y), 0.03 * Math.Cos(p.z), 0.02 * Math.Sin(p.x)));
            }
            var hdRef = new MeshHausdorffDistance(m, m2) { RelativeTolerance = 1e-4 };
            Assert.True(hdRef.Compute());

            bool prev = DMeshAABBTree3.UseFlatNearestDefault;
            DMeshAABBTree3.UseFlatNearestDefault = true;
            try {
                var hdFlat = new MeshHausdorffDistance(m, m2) { RelativeTolerance = 1e-4 };
                Assert.True(hdFlat.Compute());
                Assert.Equal(hdRef.Converged, hdFlat.Converged);
                Assert.Equal(hdRef.Subdivisions, hdFlat.Subdivisions);
                Assert.Equal(hdRef.WorstPointOnB, hdFlat.WorstPointOnB);
                Assert.Equal(BitConverter.DoubleToInt64Bits(hdRef.LowerBound), BitConverter.DoubleToInt64Bits(hdFlat.LowerBound));
                Assert.Equal(BitConverter.DoubleToInt64Bits(hdRef.UpperBound), BitConverter.DoubleToInt64Bits(hdFlat.UpperBound));
                Assert.Equal(hdRef.WorstPoint, hdFlat.WorstPoint);
                Assert.Equal(hdRef.WorstPointClosest, hdFlat.WorstPointClosest);
            } finally {
                DMeshAABBTree3.UseFlatNearestDefault = prev;
            }
        }
    }
}
