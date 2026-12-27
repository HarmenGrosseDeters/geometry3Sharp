// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bit-identity, filter, tie, degenerate, empty-mesh, modified-mesh, concurrency, and real-user
    /// tests for Step 4 flat-array paths: FindNearestHitTriangle, FindAllHitTriangles, CountCrossings/IsInside,
    /// and SegmentParity (#3369).
    /// </summary>
    public class FlatNearestStep4Tests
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
        public void BitIdenticalAcrossStrategiesFiltersAndLimits(DMeshAABBTree3.BuildStrategy strategy)
        {
            DMesh3 m = MakeDeformedSphere(12);
            var treeRef = new DMeshAABBTree3(m, false);
            treeRef.Build(strategy);
            var treeFlat = new DMeshAABBTree3(m, false) { UseFlatNearest = true };
            treeFlat.Build(strategy);
            treeFlat.EnsureFlatNearestBuilt();

            var rng = new Random(91827 + (int)strategy);
            Vector3d RandUnit()
            {
                while (true) {
                    double x = 2 * rng.NextDouble() - 1, y = 2 * rng.NextDouble() - 1, z = 2 * rng.NextDouble() - 1;
                    double l2 = x * x + y * y + z * z;
                    if (l2 > 1e-6 && l2 <= 1.0) return new Vector3d(x, y, z) / Math.Sqrt(l2);
                }
            }

            var rays = new Ray3d[305];
            for (int i = 0; i < 100; ++i) {
                Vector3d orig = 5.0 * RandUnit();
                Vector3d target = m.GetTriCentroid(rng.Next(m.MaxTriangleID));
                rays[i] = new Ray3d(orig, (target - orig).Normalized, true);
            }
            for (int i = 100; i < 200; ++i) {
                Vector3d orig = new Vector3d(rng.NextDouble() * 3 - 1.5, rng.NextDouble() * 3 - 1.5, rng.NextDouble() * 3 - 1.5);
                rays[i] = new Ray3d(orig, RandUnit(), true);
            }
            for (int i = 200; i < 300; ++i) {
                Vector3d orig = 4.0 * RandUnit();
                Vector3d aim = 2.8 * RandUnit();
                rays[i] = new Ray3d(orig, (aim - orig).Normalized, true);
            }
            // Exact edge / vertex / centroid / coplanar rays
            rays[300] = new Ray3d(new Vector3d(-5, 0, 0), Vector3d.AxisX, true);
            rays[301] = new Ray3d(m.GetVertex(0) - Vector3d.AxisX, Vector3d.AxisX, true);
            rays[302] = new Ray3d(m.GetTriCentroid(0) + Vector3d.AxisY, -Vector3d.AxisY, true);
            rays[303] = new Ray3d(m.GetVertex(0), (m.GetVertex(1) - m.GetVertex(0)).Normalized, true);
            rays[304] = new Ray3d(new Vector3d(10, 10, 10), Vector3d.AxisZ, true);

            double[] maxDists = { double.MaxValue, 4.0, 1.5, 0.0 };
            var hitsRef = new List<int>();
            var hitsFlat = new List<int>();

            foreach (Ray3d r in rays) {
                foreach (double md in maxDists) {
                    Assert.Equal(treeRef.FindNearestHitTriangle(r, md), treeFlat.FindNearestHitTriangle(r, md));
                    hitsRef.Clear(); hitsFlat.Clear();
                    int cr = treeRef.FindAllHitTriangles(r, hitsRef, md);
                    int cf = treeFlat.FindAllHitTriangles(r, hitsFlat, md);
                    Assert.Equal(cr, cf);
                    Assert.Equal(hitsRef, hitsFlat);
                }
                Assert.Equal(treeRef.IsInside(r.Origin), treeFlat.IsInside(r.Origin));
                Assert.Equal(treeRef.SegmentParity(r.Origin, r.Direction, 5.0), treeFlat.SegmentParity(r.Origin, r.Direction, 5.0));
                Assert.Equal(treeRef.SegmentParity(r.Origin, r.Direction, 1.5), treeFlat.SegmentParity(r.Origin, r.Direction, 1.5));
            }

            // Filtered queries
            Func<int, bool> filter = tid => (tid & 3) == 2;
            treeRef.TriangleFilterF = filter;
            treeFlat.TriangleFilterF = filter;
            foreach (Ray3d r in rays.Take(150)) {
                Assert.Equal(treeRef.FindNearestHitTriangle(r), treeFlat.FindNearestHitTriangle(r));
                hitsRef.Clear(); hitsFlat.Clear();
                Assert.Equal(treeRef.FindAllHitTriangles(r, hitsRef), treeFlat.FindAllHitTriangles(r, hitsFlat));
                Assert.Equal(hitsRef, hitsFlat);
                Assert.Equal(treeRef.IsInside(r.Origin), treeFlat.IsInside(r.Origin));
                // SegmentParity ignores TriangleFilterF in both paths
                Assert.Equal(treeRef.SegmentParity(r.Origin, r.Direction, 4.0), treeFlat.SegmentParity(r.Origin, r.Direction, 4.0));
            }
        }

        [Fact]
        public void BitIdenticalOnTiesDegeneratesEmptyAndModifiedMesh()
        {
            // Empty mesh
            var empty = new DMesh3();
            var eRef = new DMeshAABBTree3(empty, true);
            var eFlat = new DMeshAABBTree3(empty, true) { UseFlatNearest = true };
            Ray3d r0 = new Ray3d(new Vector3d(-3, 0, 0), Vector3d.AxisX, true);
            Assert.Equal(eRef.FindNearestHitTriangle(r0), eFlat.FindNearestHitTriangle(r0));
            var hr = new List<int>(); var hf = new List<int>();
            Assert.Equal(eRef.FindAllHitTriangles(r0, hr), eFlat.FindAllHitTriangles(r0, hf));
            Assert.Equal(hr, hf);
            Assert.Equal(eRef.SegmentParity(r0.Origin, r0.Direction, 10.0), eFlat.SegmentParity(r0.Origin, r0.Direction, 10.0));
            Assert.Equal(eRef.IsInside(r0.Origin), eFlat.IsInside(r0.Origin));
            Assert.Equal(0, eFlat.FlatNearestMemoryBytes);

            // Cube + degenerate triangles: rays through shared edges, corners, faces, and nearly-parallel grazing segments
            DMesh3 cube = MakeCubeWithDegenerates();
            var cRef = new DMeshAABBTree3(cube, true);
            var cFlat = new DMeshAABBTree3(cube, true) { UseFlatNearest = true };
            cFlat.EnsureFlatNearestBuilt();

            Ray3d[] tieRays = {
                new Ray3d(new Vector3d(-3, 0, 0), Vector3d.AxisX, true),              // hits face diagonal tie at x=-1
                new Ray3d(new Vector3d(-3, 1, 1), Vector3d.AxisX, true),              // hits cube edge / corner tie
                new Ray3d(new Vector3d(-3, -3, -3), new Vector3d(1, 1, 1).Normalized, true), // corner-to-corner tie
                new Ray3d(new Vector3d(0, -3, 0), Vector3d.AxisY, true),              // hits degenerate collinear tri + point tri
                new Ray3d(new Vector3d(0.5, -3, 0), Vector3d.AxisY, true),            // midpoint of collinear degenerate tri
                new Ray3d(new Vector3d(-2, 0.99999, 0), new Vector3d(1, 1e-6, 0).Normalized, true), // nearly parallel (SegmentParity == -1)
                new Ray3d(new Vector3d(0, 0, 0), Vector3d.AxisZ, true),               // interior origin
                new Ray3d(new Vector3d(0, 2, -2), Vector3d.AxisZ, true),              // hits point-degenerate triangle
            };
            foreach (Ray3d r in tieRays) {
                Assert.Equal(cRef.FindNearestHitTriangle(r), cFlat.FindNearestHitTriangle(r));
                hr.Clear(); hf.Clear();
                Assert.Equal(cRef.FindAllHitTriangles(r, hr), cFlat.FindAllHitTriangles(r, hf));
                Assert.Equal(hr, hf);
                Assert.Equal(cRef.SegmentParity(r.Origin, r.Direction, 5.0), cFlat.SegmentParity(r.Origin, r.Direction, 5.0));
                Assert.Equal(cRef.IsInside(r.Origin), cFlat.IsInside(r.Origin));
            }

            // Unnormalized ray throws just like reference
            Ray3d badRay = new Ray3d(Vector3d.Zero, new Vector3d(2, 0, 0), true);
            Assert.Throws<Exception>(() => cFlat.FindNearestHitTriangle(badRay));
            Assert.Throws<Exception>(() => cFlat.FindAllHitTriangles(badRay));

            // Modified mesh after Build() -> all methods throw
            cube.SetVertex(0, cube.GetVertex(0) + new Vector3d(5, 0, 0));
            Assert.Throws<Exception>(() => cFlat.FindNearestHitTriangle(r0));
            Assert.Throws<Exception>(() => cFlat.FindAllHitTriangles(r0));
            Assert.Throws<Exception>(() => cFlat.SegmentParity(r0.Origin, r0.Direction, 5.0));
            Assert.Throws<Exception>(() => cFlat.IsInside(r0.Origin));

            // Rebuild -> matches reference
            cFlat.Build();
            cRef.Build();
            cFlat.EnsureFlatNearestBuilt();
            foreach (Ray3d r in tieRays) {
                Assert.Equal(cRef.FindNearestHitTriangle(r), cFlat.FindNearestHitTriangle(r));
                Assert.Equal(cRef.SegmentParity(r.Origin, r.Direction, 5.0), cFlat.SegmentParity(r.Origin, r.Direction, 5.0));
            }
        }

        [Fact]
        public void ConcurrentLazyTriggerAndMeshRobustRepairBitIdentity()
        {
            DMesh3 m = MakeDeformedSphere(10);
            var treeRef = new DMeshAABBTree3(m, true);
            var treeFlat = new DMeshAABBTree3(m, true) { UseFlatNearest = true };
            int n = treeFlat.FlatNearestBuildThreshold * 6;
            var rng = new Random(444);
            var rays = Enumerable.Range(0, n).Select(_ => {
                Vector3d o = new Vector3d(rng.NextDouble() * 6 - 3, rng.NextDouble() * 6 - 3, rng.NextDouble() * 6 - 3);
                Vector3d d = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (d.LengthSquared < 1e-6) d = Vector3d.AxisX;
                return new Ray3d(o, d.Normalized, true);
            }).ToArray();

            var expHit = new int[n];
            var expAll = new int[n];
            var expSeg = new int[n];
            for (int i = 0; i < n; ++i) {
                expHit[i] = treeRef.FindNearestHitTriangle(rays[i]);
                expAll[i] = treeRef.FindAllHitTriangles(rays[i]);
                expSeg[i] = treeRef.SegmentParity(rays[i].Origin, rays[i].Direction, 3.0);
            }
            var gotHit = new int[n];
            var gotAll = new int[n];
            var gotSeg = new int[n];
            Parallel.For(0, n, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => {
                gotHit[i] = treeFlat.FindNearestHitTriangle(rays[i]);
                gotAll[i] = treeFlat.FindAllHitTriangles(rays[i]);
                gotSeg[i] = treeFlat.SegmentParity(rays[i].Origin, rays[i].Direction, 3.0);
            });
            Assert.Equal(expHit, gotHit);
            Assert.Equal(expAll, gotAll);
            Assert.Equal(expSeg, gotSeg);
            Assert.Equal(1, treeFlat.FlatNearestBuildCount);

            // Real user: MeshRobustRepair bit-identical on a damaged closed mesh (hole + flipped faces)
            DMesh3 damaged1 = MakeDeformedSphere(8);
            int[] toRemove = damaged1.TriangleIndices().Take(4).ToArray();
            foreach (int t in toRemove) damaged1.RemoveTriangle(t, true, false);
            foreach (int t in damaged1.TriangleIndices().Take(3).ToArray()) damaged1.ReverseTriOrientation(t);
            DMesh3 damaged2 = new DMesh3(damaged1, false, MeshComponents.None);

            var repRef = new MeshRobustRepair(damaged1);
            bool okRef = repRef.Apply();

            bool prev = DMeshAABBTree3.UseFlatNearestDefault;
            DMeshAABBTree3.UseFlatNearestDefault = true;
            try {
                var repFlat = new MeshRobustRepair(damaged2);
                bool okFlat = repFlat.Apply();
                Assert.Equal(okRef, okFlat);
                Assert.Equal(repRef.ResultReason, repFlat.ResultReason);
                Assert.Equal(repRef.Mesh.VertexCount, repFlat.Mesh.VertexCount);
                Assert.Equal(repRef.Mesh.TriangleCount, repFlat.Mesh.TriangleCount);
                foreach (int v in repRef.Mesh.VertexIndices())
                    Assert.Equal(repRef.Mesh.GetVertex(v), repFlat.Mesh.GetVertex(v));
                foreach (int t in repRef.Mesh.TriangleIndices())
                    Assert.Equal(repRef.Mesh.GetTriangle(t), repFlat.Mesh.GetTriangle(t));
            } finally {
                DMeshAABBTree3.UseFlatNearestDefault = prev;
            }
        }
    }
}
