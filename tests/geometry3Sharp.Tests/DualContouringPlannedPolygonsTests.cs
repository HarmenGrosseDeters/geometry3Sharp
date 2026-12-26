using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DualContouring works out its polygons ahead on several threads (<see cref="DualContouring.PlanLeast"/>). The mesh, its ids and the
    /// counters must be those of the way one by one, for a serial run and for any size of the batches.
    /// </summary>
    public class DualContouringPlannedPolygonsTests
    {
        const int N = 40;

        // a slanted gyroid (saddles: ambiguous faces, cells with several patches) cut by a ball
        static double Value(Vector3d p)
        {
            Vector3d q = 0.55 * new Vector3d(p.x + 0.3 * p.y, p.y - 0.2 * p.z, p.z + 0.1 * p.x);
            double g = Math.Abs(Math.Sin(q.x) * Math.Cos(q.y) + Math.Sin(q.y) * Math.Cos(q.z) + Math.Sin(q.z) * Math.Cos(q.x)) - 0.35;
            return Math.Max(g, (p - new Vector3d(N / 2.0, N / 2.0, N / 2.0)).Length - 0.44 * N);
        }

        class Field : ImplicitFunction3d
        {
            public double Scale = 1;
            public double Value(ref Vector3d p) { return Scale * DualContouringPlannedPolygonsTests.Value(p / Scale); }
        }

        static DualContouring Contour(bool sparse, bool parallel, double scale = 1)
        {
            var dc = new DualContouring() {
                Implicit = new Field() { Scale = scale }, InsideIsLess = true, Simplify = false, CellSize = scale, ParallelCompute = parallel,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, scale * N * Vector3d.One)
            };
            if (sparse) {
                var cells = new List<Vector3i>();
                for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) for (int k = 0; k < N; ++k) cells.Add(new Vector3i(i, j, k));
                dc.CandidateCells = cells;
                dc.NodeValueF = v => scale * Value(new Vector3d(v.x, v.y, v.z));
                dc.NodeValuesAreStored = true;
            }
            return dc;
        }

        static void AssertSame(DualContouring a, DualContouring b, double scale = 1)
        {
            Assert.Equal(a.Mesh.MaxVertexID, b.Mesh.MaxVertexID);
            Assert.Equal(a.Mesh.MaxTriangleID, b.Mesh.MaxTriangleID);
            for (int v = 0; v < a.Mesh.MaxVertexID; ++v) {
                Assert.Equal(a.Mesh.IsVertex(v), b.Mesh.IsVertex(v));
                if (a.Mesh.IsVertex(v)) Assert.Equal(scale * a.Mesh.GetVertex(v), b.Mesh.GetVertex(v));
            }
            for (int t = 0; t < a.Mesh.MaxTriangleID; ++t) {
                Assert.Equal(a.Mesh.IsTriangle(t), b.Mesh.IsTriangle(t));
                if (a.Mesh.IsTriangle(t)) Assert.Equal(a.Mesh.GetTriangle(t), b.Mesh.GetTriangle(t));
            }
            Assert.Equal(Counters(a), Counters(b));
        }

        static string Counters(DualContouring dc)
        {
            return string.Join(" ", dc.NonManifoldTriangles, dc.CoveredTriangles, dc.FaceVertices, dc.EdgeVertices, dc.ForcedDiagonals, dc.DegenerateSplitsAvoided,
                dc.SelfIntersectionsFound, dc.SelfIntersectionsLeft, dc.SelfIntersectionFree, dc.CrossingCount);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PlannedPolygons_GiveTheMeshOfTheOnesMadeOneByOne(bool sparse)
        {
            var serial = Contour(sparse, false);
            serial.Generate();
            // the case has what the plan must tell apart
            Assert.True(serial.CrossingCount > 2 * serial.PlanLeast, "crossings " + serial.CrossingCount);
            Assert.True(serial.FaceVertices > 0, "no face vertex");
            Assert.True(serial.EdgeVertices > 0, "no edge vertex");
            Assert.True(serial.ForcedDiagonals > 0, "no forced diagonal");
            Assert.True(serial.Mesh.IsClosed());
            Assert.True(serial.SelfIntersectionFree);

            var oneByOne = Contour(sparse, true);
            oneByOne.PlanLeast = int.MaxValue;
            oneByOne.Generate();
            AssertSame(serial, oneByOne);
            foreach (int batch in new[] { 1 << 16, 1000, 512, 4097 }) {
                var planned = Contour(sparse, true);
                planned.PlanBatch = batch;
                planned.Generate();
                AssertSame(serial, planned);
                planned.Generate();     // again on the same instance
                AssertSame(serial, planned);
            }
        }

        [Fact]
        public void PlannedPolygons_ScaledByAPowerOfTwo_GiveTheSameMesh()
        {
            var one = Contour(true, true);
            one.Generate();
            foreach (double scale in new[] { Math.Pow(2, -20), 0.5, Math.Pow(2, 20) }) {
                var scaled = Contour(true, true, scale);
                scaled.Generate();
                AssertSame(one, scaled, scale);
            }
        }
    }
}
