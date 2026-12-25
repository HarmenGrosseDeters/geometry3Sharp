using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.dcB
{
    public class DualContouringFindingsTests
    {
        sealed class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Volume(DMesh3 m, Vector3d c)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i i = m.GetTriangle(t);
                v += (m.GetVertex(i.a) - c).Dot((m.GetVertex(i.b) - c).Cross(m.GetVertex(i.c) - c)) / 6;
            }
            return v;
        }
        static double Ball(double r) { return 4.0 / 3.0 * Math.PI * r * r * r; }

        static DualContouring UniformSphere(double cell)
        {
            return new DualContouring() {
                Implicit = new Fn(p => p.Length - 1), InsideIsLess = true, CellSize = cell, Simplify = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.5)
            };
        }

        // S1. Promise (DualContouring.Qef.cs, solve_qef): "minimize the QEF over the cell instead. It is convex, so the minimum is the best
        // feasible one of ... the solutions with 1, 2 or 3 coordinates fixed at the cell bounds".
        // Planes 0.6y+0.8z=0.7, 0.6x+0.8y=1.18, z=0.5 meet at (1.3, 0.5, 0.5), outside the unit cell; the points are on edges of the cell. By hand, with x = 0.99
        // (margin 0.01): y + 0.48 z = 0.8888, 0.48 y + 1.64 z = 1.06, so y = 0.948832 / 1.4096 = 0.673121, z = 0.633376 / 1.4096 = 0.449330.
        [Fact]
        public void DualContouring_SolveQef_MinimumOnACellFaceIsMissed()
        {
            Vector3d[] pts = { new Vector3d(0, 1, 0.125), new Vector3d(1, 0.725, 0), new Vector3d(0, 0, 0.5) };
            Vector3d[] nrm = { new Vector3d(0, 0.6, 0.8), new Vector3d(0.6, 0.8, 0), new Vector3d(0, 0, 1) };
            Func<Vector3d, double> err = p => {
                double e = 0;
                for (int i = 0; i < 3; ++i) { double d = nrm[i].Dot(p - pts[i]); e += d * d; }
                return e;
            };
            Vector3d mass, plane; bool feature;
            Vector3d x = new DualContouring().solve_qef(new SymmetricEigenSolver(3, 64), Vector3d.Zero, 1.0, new List<int> { 0, 1, 2 }, pts, nrm, out mass, out plane, out feature);
            // brute force over the cell shrunk by the margin
            double best = double.MaxValue; Vector3d at = Vector3d.Zero;
            for (int i = 0; i <= 49; ++i) for (int j = 0; j <= 49; ++j) for (int k = 0; k <= 49; ++k) {
                var p = new Vector3d(0.01 + 0.02 * i, 0.01 + 0.02 * j, 0.01 + 0.02 * k);
                double e = err(p);
                if (e < best) { best = e; at = p; }
            }
            var expected = new Vector3d(0.99, 0.948832 / 1.4096, 0.633376 / 1.4096);
            Assert.True(err(x) <= best && x.Distance(expected) < 1e-6,
                "expected vertex " + expected + " (error " + err(expected) + ", best of a brute force grid " + best + " at " + at + "), actual " + x + " (error " + err(x) + ")");
        }

        // S2. Promise: Generate() contours Implicit at IsoValue ("inside is where the field is greater than IsoValue; set InsideIsLess for SDFs");
        // |p| - 1 at the level 0.25 is the sphere of radius 1.25, volume 4/3 pi 1.25^3 = 8.18.
        [Fact]
        public void DualContouring_Generate_SecondCallIgnoresNewIsoValue()
        {
            DualContouring dc = UniformSphere(0.125);
            dc.Generate();
            dc.IsoValue = 0.25;
            dc.Generate();
            double v = Volume(dc.Mesh, Vector3d.Zero), expected = Ball(1.25);
            Assert.True(Math.Abs(v - expected) < 0.05 * expected, "expected volume " + expected + ", actual " + v);
        }

        // S2, another setting. Promise: "public double CellSize"; about two triangles per crossed grid edge, so half the cell gives about 4 times the triangles.
        // The crossed edges of the finer grid are counted here.
        [Fact]
        public void DualContouring_Generate_SecondCallIgnoresNewCellSize()
        {
            DualContouring dc = UniformSphere(0.25);
            dc.Generate();
            dc.CellSize = 0.125;
            dc.Generate();
            int crossed = 0;
            Func<int, int, int, bool> inside = (i, j, k) => (new Vector3d(-1.5, -1.5, -1.5) + 0.125 * new Vector3d(i, j, k)).Length - 1 < 0;
            for (int i = 0; i < 24; ++i) for (int j = 0; j < 24; ++j) for (int k = 0; k < 24; ++k) {
                bool a = inside(i, j, k);
                if (a != inside(i + 1, j, k)) crossed++;
                if (a != inside(i, j + 1, k)) crossed++;
                if (a != inside(i, j, k + 1)) crossed++;
            }
            Assert.True(dc.Mesh.TriangleCount >= 2 * crossed, "expected at least " + 2 * crossed + " triangles (two per crossed edge), actual " + dc.Mesh.TriangleCount);
        }

        // S3. Promise (DualContouring.ClampedFaceVertices): only "face vertices not placed at the in-face QEF point of their segment (it was outside the region that
        // keeps the fans of the face apart, or the Hermite data was missing)" are counted. Field yz + x^2 - 0.1: the face x = 0, y, z in [-0.5, 0.5]
        // is ambiguous between two single-patch cells. Its crossings (0.5, 0.2), (0.2, 0.5) have the normals (0.2, 0.5), (0.5, 0.2): the tangent lines
        // 0.2y + 0.5z = 0.2 and 0.5y + 0.2z = 0.2 meet at y = z = 2/7, inside the allowed triangle. The other segment is its mirror image.
        [Fact]
        public void DualContouring_FaceVertices_UniformGridNeverUsesTheInFaceQef()
        {
            var dc = new DualContouring() {
                Implicit = new Fn(p => p.y * p.z + p.x * p.x - 0.1), CellSize = 1, Simplify = false,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1.5, -1.5), new Vector3d(1, 1.5, 1.5))
            };
            dc.Generate();
            Assert.Equal(2, dc.FaceVertices);
            foreach (int v in dc.faceVertexIds) {
                Vector3d p = dc.Mesh.GetVertex(v);
                Assert.True(p.x == 0 && Math.Abs(Math.Abs(p.y) - 2.0 / 7) < 1e-6 && Math.Abs(p.y - p.z) < 1e-6,
                    "expected the face vertex (0, y, y) with |y| = " + 2.0 / 7 + ", actual " + p + "; ClampedFaceVertices expected 0, actual " + dc.ClampedFaceVertices);
            }
            Assert.True(dc.ClampedFaceVertices == 0, "expected 0 clamped face vertices, actual " + dc.ClampedFaceVertices);
        }

        // S7. Promise: "inside is where the field is greater than IsoValue", and "The polygon normal must point from inside to outside". |p| - 0.5 > 0 is
        // everything but a ball: the surface is a cavity, its normals point into the ball, its volume is -4/3 pi 0.5^3. It does not touch the bounds.
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void DualContouring_Generate_CavityIsTurnedInsideOut(bool simplify)
        {
            var dc = new DualContouring() {
                Implicit = new Fn(p => p.Length - 0.5), InsideIsLess = false, CellSize = 0.1, Simplify = simplify,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.03)
            };
            dc.Generate();
            Assert.True(dc.Mesh.IsClosed());
            double v = Volume(dc.Mesh, Vector3d.Zero), expected = -Ball(0.5);
            Assert.True(Math.Abs(v - expected) < 0.25 * Math.Abs(expected), "expected signed volume " + expected + ", actual " + v);
        }

        // S5. Promise: HiddenEdges are "the hidden gap / wall edges of the last FindCrossings (end points as passed to HiddenGapF / HiddenWallF)", HiddenGapEdges
        // their number. A thin gap at x = 0.06 in a ball of radius 1.01, first with the cell 0.25, then with 0.125: the edges with both ends in the ball that
        // straddle x = 0.06 are counted here.
        [Fact]
        public void DualContouring_HiddenGapEdges_KeptFromTheGridBefore()
        {
            double h = 0;
            Func<Vector3i, Vector3d> pos = n => new Vector3d(-1.5, -1.5, -1.5) + h * new Vector3d(n.x, n.y, n.z);
            Func<Vector3d, double> ball = p => p.Length - 1.01;
            var dc = new DualContouring() {
                Implicit = new Fn(ball), InsideIsLess = true, Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.5),
                NodeValueF = n => ball(pos(n)), HiddenGapF = (a, b) => (a.x < 0.06) != (b.x < 0.06)
            };
            foreach (int cells in new[] { 12, 24 }) {
                h = 3.0 / cells;
                var all = new List<Vector3i>();
                for (int k = 0; k < cells; ++k) for (int j = 0; j < cells; ++j) for (int i = 0; i < cells; ++i) all.Add(new Vector3i(i, j, k));
                dc.CellSize = h;
                dc.CandidateCells = all;
                dc.FindCrossings();
                int expected = 0;
                for (int k = 0; k <= cells; ++k) for (int j = 0; j <= cells; ++j) for (int i = 0; i < cells; ++i) {
                    Vector3d a = pos(new Vector3i(i, j, k)), b = pos(new Vector3i(i + 1, j, k));
                    if (ball(a) < 0 && ball(b) < 0 && (a.x < 0.06) != (b.x < 0.06)) expected++;
                }
                foreach (DualContouring.HiddenEdge e in dc.HiddenEdges)
                    Assert.True(Math.Abs(e.A.Distance(e.B) - h) < 1e-9, "cell " + h + ": expected hidden edges of length " + h + ", actual " + e.A + " - " + e.B);
                Assert.True(dc.HiddenGapEdges == expected, "cell " + h + ": expected " + expected + " hidden gap edges, actual " + dc.HiddenGapEdges);
            }
        }

        // S4. Promise: "Cell (i,j,k) spans Bounds.Min + CellSize * [i,i+1] x [j,j+1] x [k,k+1]", with no range of the indices. A ball of radius 3 at x = 600000 (a UTM
        // easting) on a grid from 0 with the cell 0.5, so cells around i = 1200000: a closed surface of volume 4/3 pi 27 = 113.1, or a refusal (ArgumentException).
        [Fact]
        public void DualContouring_SparseCells_BeyondIndex2Pow20GiveABrokenSurface()
        {
            var c = new Vector3d(600000.1, 10.2, 10.3);
            Func<Vector3d, double> ball = p => p.Distance(c) - 3;
            var all = new List<Vector3i>();
            for (int k = 10; k < 32; ++k) for (int j = 10; j < 32; ++j) for (int i = 1199990; i < 1200012; ++i) all.Add(new Vector3i(i, j, k));
            var dc = new DualContouring() {
                Implicit = new Fn(ball), InsideIsLess = true, CellSize = 0.5, ParallelCompute = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(600010, 20, 20)), CandidateCells = all,
                NodeValueF = n => ball(0.5 * new Vector3d(n.x, n.y, n.z))
            };
            try { dc.Generate(); } catch (ArgumentException) { return; }     // a refusal would be right too
            double v = Volume(dc.Mesh, c), expected = Ball(3);
            Assert.True(dc.Mesh.IsClosed() && Math.Abs(v - expected) < 0.1 * expected,
                "expected a closed surface of volume " + expected + ", actual closed " + dc.Mesh.IsClosed() + ", volume " + v + ", " + dc.Mesh.TriangleCount + " triangles");
        }

        // S6. Promise: Generate() contours Implicit on the grid of Bounds and CellSize. A FindCrossings() for a new cell size is cancelled, then Generate() runs without a
        // cancel: the unit sphere, volume 4/3 pi = 4.19.
        [Fact]
        public void DualContouring_FindCrossings_CancelledCallMixesOldEdgesWithTheNewGrid()
        {
            DualContouring dc = UniformSphere(0.25);
            dc.Generate();
            dc.CellSize = 0.125;
            dc.CancelF = () => true;
            dc.FindCrossings();
            dc.CancelF = () => false;
            dc.Generate();
            double v = Volume(dc.Mesh, Vector3d.Zero), expected = Ball(1);
            Assert.True(Math.Abs(v - expected) < 0.1 * expected, "expected volume " + expected + ", actual " + v + ", bounds " + dc.Mesh.GetBounds());
        }

        // S8. Promise: "Sparse mode: if CandidateCells is set, only those cells ... are contoured"; without them Implicit is sampled "on the whole grid" of CellSize.
        // The unit sphere on one instance: refined first, then dense.
        [Fact]
        public void DualContouring_DenseGrid_AfterARefinedRunIsShrunk()
        {
            DualContouring dc = UniformSphere(0.25);
            Func<double, Func<Vector3i, double>> node = h => (n => (new Vector3d(-1.5, -1.5, -1.5) + h * new Vector3d(n.x, n.y, n.z)).Length - 1);
            var all = new List<Vector3i>();
            for (int k = 0; k < 12; ++k) for (int j = 0; j < 12; ++j) for (int i = 0; i < 12; ++i) all.Add(new Vector3i(i, j, k));
            dc.CandidateCells = all;
            dc.NodeValueF = node(0.25);
            var fine = new List<Vector3i>();
            for (int q = 0; q < 8; ++q) fine.Add(new Vector3i(4 + (q & 1), 12 + ((q >> 1) & 1), 12 + (q >> 2)));
            dc.SetRefinement(2, new List<Vector3i> { new Vector3i(2, 6, 6) }, fine, node(0.125));
            dc.Generate();
            dc.CandidateCells = null;
            dc.NodeValueF = null;
            dc.FindCrossings();
            dc.Generate();
            Assert.True(dc.Mesh.TriangleCount > 0);
            foreach (int v in dc.Mesh.VertexIndices()) {
                double r = dc.Mesh.GetVertex(v).Length;
                Assert.True(Math.Abs(r - 1) < 0.1, "expected every vertex at the distance 1 (+- 0.1) from the origin, actual " + r + " at " + dc.Mesh.GetVertex(v));
            }
        }

        // S9. A cancelled Generate() has no result: with Simplify = true (the default) Mesh is null then, and MeshWindingNumberSolidify reads "return null;    // cancelled"
        // from it. With Simplify = false the mesh of the run before stays and reads as the result.
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void DualContouring_Generate_CancelledRunKeepsTheMeshOfTheRunBefore(bool simplify)
        {
            DualContouring dc = UniformSphere(0.25);
            dc.Simplify = simplify;
            dc.Generate();
            dc.CancelF = () => true;
            dc.Generate();
            Assert.True(dc.Mesh == null, "expected no mesh after a cancelled run, actual " + (dc.Mesh == null ? 0 : dc.Mesh.TriangleCount) + " triangles of the run before");
        }
    }
}
