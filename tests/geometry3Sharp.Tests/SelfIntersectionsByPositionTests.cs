using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRepairMetrics.SelfIntersectionsByPosition: the pairs that ExactMeshArrangement counts for a mesh, without its arrangement (#4018).
    /// SolidBooleanPipeline asks it about the copies of its input repair.
    /// </summary>
    public class SelfIntersectionsByPositionTests
    {
        // the count that the pipeline took before
        static int ByArrangement(DMesh3 mesh)
        {
            var a = new ExactMeshArrangement(new List<DMesh3> { mesh }) { SelfIntersections = true };
            a.TriangulateMeshes = new[] { false };
            a.Compute();
            return a.SelfIntersectingPairs;
        }

        static DMesh3 Sphere(int n, Vector3d center)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = n, Radius = 1 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) new MeshEditor(m).AppendMesh(p);
            return m;
        }

        // every triangle with vertices of its own
        static DMesh3 Unwelded(DMesh3 m)
        {
            var o = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                o.AppendTriangle(o.AppendVertex(m.GetVertex(tv.a)), o.AppendVertex(m.GetVertex(tv.b)), o.AppendVertex(m.GetVertex(tv.c)));
            }
            return o;
        }

        // triangles between points of a small grid: many coplanar, doubled and degenerate ones, corners on faces and edges
        static DMesh3 GridTriangles(int seed, int count)
        {
            var r = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i < count; ++i)
                m.AppendTriangle(m.AppendVertex(new Vector3d(r.Next(5), r.Next(5), r.Next(5))), m.AppendVertex(new Vector3d(r.Next(5), r.Next(5), r.Next(5))),
                                 m.AppendVertex(new Vector3d(r.Next(5), r.Next(5), r.Next(5))));
            return m;
        }

        static DMesh3 Crossing() { return Join(Sphere(6, Vector3d.Zero), Sphere(7, new Vector3d(0.7, 0.2, 0.1))); }

        [Fact]
        public void EqualsTheArrangement()
        {
            var meshes = new List<DMesh3> { Sphere(6, Vector3d.Zero), Unwelded(Sphere(6, Vector3d.Zero)), Crossing(), Unwelded(Crossing()),
                                            Join(Sphere(6, Vector3d.Zero), Sphere(6, Vector3d.Zero)), new DMesh3() };
            for (int seed = 1; seed <= 40; ++seed) meshes.Add(GridTriangles(seed, 5 + seed));
            int withPairs = 0;
            foreach (DMesh3 m in meshes) {
                int expected = ByArrangement(m);
                Assert.Equal(expected, MeshRepairMetrics.SelfIntersectionsByPosition(m));
                Assert.Equal(expected > 0, MeshRepairMetrics.SelfIntersectionsByPosition(m, 0) > 0);
                if (expected > 0) ++withPairs;
            }
            Assert.True(withPairs > 40);
        }

        [Fact]
        public void VerticesAtOnePositionAreOne()
        {
            // an unwelded sphere touches itself at every edge; the same sphere twice has each triangle on its double and nothing else
            DMesh3 sphere = Sphere(6, Vector3d.Zero);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersectionsByPosition(Unwelded(sphere)));
            Assert.True(MeshRepairMetrics.SelfIntersections(Unwelded(sphere)) > sphere.TriangleCount);
            Assert.Equal(sphere.TriangleCount, MeshRepairMetrics.SelfIntersectionsByPosition(Join(sphere, sphere)));
        }

        [Fact]
        public void ZeroAndMinusZeroAreOnePosition()
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(new Vector3d(0.0, 0, 0)), m.AppendVertex(new Vector3d(0.0, 1, 0)), m.AppendVertex(new Vector3d(1, 0, 0)));
            m.AppendTriangle(m.AppendVertex(new Vector3d(-0.0, 1, 0)), m.AppendVertex(new Vector3d(-0.0, 0, -0.0)), m.AppendVertex(new Vector3d(-1, 0, 0)));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersectionsByPosition(m));
            Assert.Equal(0, ByArrangement(m));
        }

        [Fact]
        public void CrowdedTriangles_NeedNoIntersectionPoints()
        {
            // 1.2 million pairs: the arrangement ran out of 15 GB of memory for their points
            var r = new Random(1);
            Func<Vector3d> point = () => new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
            var m = new DMesh3();
            for (int i = 0; i < 3000; ++i)
                m.AppendTriangle(m.AppendVertex(point()), m.AppendVertex(point()), m.AppendVertex(point()));
            Assert.Equal(MeshRepairMetrics.SelfIntersections(m), MeshRepairMetrics.SelfIntersectionsByPosition(m));
            Assert.InRange(MeshRepairMetrics.SelfIntersectionsByPosition(m, 10), 11, 1000);
        }

        [Fact]
        public void Limit_IsCompleteUpToIt_AndExceededAboveIt()
        {
            DMesh3 m = Crossing();
            int all = ByArrangement(m);
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;        // (several threads can go further above the limit)
            try {
                Assert.Equal(all, MeshRepairMetrics.SelfIntersectionsByPosition(m, all));
                Assert.Equal(all, MeshRepairMetrics.SelfIntersectionsByPosition(m, all - 1));
                Assert.Equal(6, MeshRepairMetrics.SelfIntersectionsByPosition(m, 5));
            } finally { gParallel.SerialOnThisThread = before; }
        }

        [Fact]
        public void HubsWithUnweldedCorners_AndIdsWithGaps_EqualTheArrangement()
        {
            // a fan of 90 triangles around one vertex, each with a rim of its own (neighbours touch at an edge, by position only), and one crossing triangle
            const int n = 90;
            var m = new DMesh3();
            for (int k = 0; k < 50; ++k) m.AppendVertex(new Vector3d(100 + k, 0, 0));
            int hub = m.AppendVertex(new Vector3d(0, 0, 1));
            Func<int, int> rim = i => m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * (i % n) / n), Math.Sin(2 * Math.PI * (i % n) / n), 0));
            for (int i = 0; i < n; ++i) m.AppendTriangle(hub, rim(i), rim(i + 1));
            for (int k = 0; k < 50; ++k) m.RemoveVertex(k);
            Assert.True(m.MaxVertexID > m.VertexCount);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersectionsByPosition(m));
            Assert.Equal(1, MeshRepairMetrics.LastJoinHubs);
            Assert.True(MeshRepairMetrics.SelfIntersections(m) >= n);
            m.AppendTriangle(m.AppendVertex(new Vector3d(-2, -2, 0.5)), m.AppendVertex(new Vector3d(2, -2, 0.5)), m.AppendVertex(new Vector3d(0, 3, 0.5)));
            int pairs = ByArrangement(m);
            Assert.True(pairs >= n);
            Assert.Equal(pairs, MeshRepairMetrics.SelfIntersectionsByPosition(m));
        }

        [Fact]
        public void PositionsOneRoundingStepApart_AreTwo()
        {
            // two triangles that meet at a corner, and the same with that corner of one of them moved into the other by one step
            foreach (double x in new[] { 0.5, BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(0.5) - 1) }) {
                var m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, 0)), m.AppendVertex(new Vector3d(0.5, 0.5, 0)), m.AppendVertex(new Vector3d(0, 1, 0)));
                m.AppendTriangle(m.AppendVertex(new Vector3d(x, 0.5, 0)), m.AppendVertex(new Vector3d(2, 0.5, 1)), m.AppendVertex(new Vector3d(2, 0.5, -1)));
                Assert.Equal(x == 0.5 ? 0 : 1, MeshRepairMetrics.SelfIntersectionsByPosition(m));
                Assert.Equal(x == 0.5 ? 0 : 1, ByArrangement(m));
            }
        }

        [Fact]
        public void AllSimilarities_SameCount_ParallelEqualsSerial()
        {
            DMesh3 crossing = Unwelded(Crossing()), twice = Join(Sphere(5, Vector3d.Zero), Sphere(5, Vector3d.Zero));
            int crossingPairs = ByArrangement(crossing), twicePairs = twice.TriangleCount / 2;
            Assert.True(crossingPairs > 20);
            foreach (Similarity s in Similarity.All()) {
                Assert.Equal(crossingPairs, MeshRepairMetrics.SelfIntersectionsByPosition(Invariance.Transformed(crossing, s)));
                Assert.Equal(ByArrangement(Invariance.Transformed(twice, s)), MeshRepairMetrics.SelfIntersectionsByPosition(Invariance.Transformed(twice, s)));
                if (s.IsExact) Assert.Equal(twicePairs, MeshRepairMetrics.SelfIntersectionsByPosition(Invariance.Transformed(twice, s)));
            }
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try { Assert.Equal(crossingPairs, MeshRepairMetrics.SelfIntersectionsByPosition(crossing)); } finally { gParallel.SerialOnThisThread = before; }
        }

        [Fact]
        public void Cancelled_IsMinusOne()
        {
            var cancel = new CancellationTokenSource();
            Assert.True(MeshRepairMetrics.SelfIntersectionsByPosition(Crossing(), int.MaxValue, cancel.Token) > 0);
            Assert.True(MeshRepairMetrics.LastJoinWork > 0);
            cancel.Cancel();
            Assert.Equal(-1, MeshRepairMetrics.SelfIntersectionsByPosition(Crossing(), int.MaxValue, cancel.Token));
            Assert.Equal(0, MeshRepairMetrics.LastJoinWork);     // (it stopped at once)
            Assert.Equal(-1, MeshRepairMetrics.SelfIntersectionsByPosition(Sphere(6, Vector3d.Zero), 0, cancel.Token));
        }
    }
}
