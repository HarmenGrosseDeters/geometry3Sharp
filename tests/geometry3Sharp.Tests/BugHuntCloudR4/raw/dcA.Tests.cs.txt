using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.dcA
{
    public class DualContouringHuntTests
    {
        class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) { return F(p); }
        }

        static double MaxNorm(Vector3d v) { return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))); }

        static AxisAlignedBox3d Cube(double half)
        {
            return new AxisAlignedBox3d(new Vector3d(-half, -half, -half), new Vector3d(half, half, half));
        }

        // sign-changing edges of the grid from Bounds.Min with ceil(size / cell) + 1 nodes per axis, counted here
        static int SignChangingEdges(Func<Vector3d, bool> inside, AxisAlignedBox3d b, double cell)
        {
            int n = (int)Math.Ceiling((b.Max.x - b.Min.x) / cell) + 1;
            var v = new bool[n, n, n];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k)
                v[i, j, k] = inside(b.Min + cell * new Vector3d(i, j, k));
            int count = 0;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k) {
                if (i + 1 < n && v[i, j, k] != v[i + 1, j, k]) count++;
                if (j + 1 < n && v[i, j, k] != v[i, j + 1, k]) count++;
                if (k + 1 < n && v[i, j, k] != v[i, j, k + 1]) count++;
            }
            return count;
        }

        // S1. Promise (solve_qef): "minimize the QEF over the cell instead. It is convex, so the minimum is the best feasible one of the
        // unconstrained solution and the solutions with 1, 2 or 3 coordinates fixed at the cell bounds".
        // Cell [0,1]^3 with the planes x = 0.4, x + y = 1 and 0.5 x + z = 1.4, whose common point (0.4, 0.6, 1.2) is above the cell.
        // By hand: z = 0.99 (the margin), then (x, y) minimizes (x-0.4)^2 + (x+y-1)^2 / 2 + (0.5 x - 0.41)^2 / 1.25, so y = 1 - x and x = 0.47:
        // error 0.07^2 + 0.175^2 / 1.25 = 0.0294.
        [Fact]
        public void DualContouring_SolveQef_VertexIsNotTheMinimumOverTheCell()
        {
            Vector3d[] points = { new Vector3d(0.4, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5), new Vector3d(1, 0.5, 0.9) };
            Vector3d[] normals = { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0).Normalized, new Vector3d(0.5, 0, 1).Normalized };
            Vector3d mass, plane; bool feature;
            Vector3d v = new DualContouring().solve_qef(new SymmetricEigenSolver(3, 64), Vector3d.Zero, 1.0, new List<int> { 0, 1, 2 }, points, normals,
                out mass, out plane, out feature);
            Func<Vector3d, double> error = p => {
                double e = 0;
                for (int i = 0; i < 3; ++i) { double d = normals[i].Dot(p - points[i]); e += d * d; }
                return e;
            };
            // brute force over the cell without its margin (step 0.01)
            double best = double.MaxValue; Vector3d at = Vector3d.Zero;
            for (int i = 1; i < 100; ++i) for (int j = 1; j < 100; ++j) for (int k = 1; k < 100; ++k) {
                var p = new Vector3d(0.01 * i, 0.01 * j, 0.01 * k);
                double e = error(p);
                if (e < best) { best = e; at = p; }
            }
            Assert.True(error(v) <= best + 1e-6, "expected the minimum " + best + " at " + at + ", actual " + error(v) + " at " + v);
        }

        // S2. Promise (ClampedFaceVertices): "face vertices not placed at the in-face QEF point of their segment (it was outside the region that keeps
        // the fans of the face apart, or the Hermite data was missing): the sharpness there is not kept".
        // A block with two overlapping box voids (half width 0.6 cells) around the nodes (1,1,0) and (1,0,1). On the face x = 1, 0 <= y, z <= 1 the
        // material ends in the corners (y, z) = (0.4, 0.4) and (0.6, 0.6): the tangent lines y = 0.4, z = 0.4 and y = 0.6, z = 0.6 meet there, inside
        // the allowed triangles.
        [Fact]
        public void DualContouring_Generate_FaceVertexOfAnUnrefinedGridIsNotOnTheCrease()
        {
            Func<Vector3d, double> f = p => {
                double voids = Math.Min(MaxNorm(p - new Vector3d(1, 1, 0)), MaxNorm(p - new Vector3d(1, 0, 1))) - 0.6;
                return Math.Min(voids, 3.3 - MaxNorm(p - new Vector3d(1, 0.5, 0.5)));      // > 0 in the material
            };
            var dc = new DualContouring() {
                Implicit = new Fn() { F = f }, CellSize = 1, Bounds = new AxisAlignedBox3d(new Vector3d(-4, -4, -4), new Vector3d(6, 5, 5)),
                Simplify = false, ResolveSelfIntersections = false
            };
            dc.Generate();
            Assert.Equal(2, dc.FaceVertices);
            double d0 = double.MaxValue, d1 = double.MaxValue;
            foreach (int v in dc.Mesh.VertexIndices()) {
                Vector3d p = dc.Mesh.GetVertex(v);
                d0 = Math.Min(d0, p.Distance(new Vector3d(1, 0.4, 0.4)));
                d1 = Math.Min(d1, p.Distance(new Vector3d(1, 0.6, 0.6)));
            }
            Assert.True(d0 < 1e-6 && d1 < 1e-6 && dc.ClampedFaceVertices == 0, "expected vertices on the creases at (1, 0.4, 0.4) and (1, 0.6, 0.6) and "
                + "0 clamped face vertices, actual distances " + d0 + ", " + d1 + ", clamped " + dc.ClampedFaceVertices);
        }

        // S3. Promise: CellSize is the cell size of the contour that Generate makes ("Dual Contouring of an implicit function on a uniform grid"); two
        // triangles or more per sign-changing grid edge. The edges are counted here.
        [Fact]
        public void DualContouring_Generate_SecondCallWithAnotherCellSizeGivesTheOldMesh()
        {
            AxisAlignedBox3d bounds = Cube(1.5);
            var dc = new DualContouring() {
                Implicit = new Fn() { F = p => p.Length - 0.97 }, InsideIsLess = true, Bounds = bounds, CellSize = 0.25, Simplify = false
            };
            dc.Generate();
            int coarse = SignChangingEdges(p => p.Length < 0.97, bounds, 0.25);
            Assert.True(dc.Mesh.TriangleCount >= 2 * coarse, "first run: expected at least " + 2 * coarse + ", actual " + dc.Mesh.TriangleCount);
            dc.CellSize = 0.125;
            dc.Generate();
            int fine = SignChangingEdges(p => p.Length < 0.97, bounds, 0.125);
            Assert.True(dc.Mesh.TriangleCount >= 2 * fine, "second run: expected at least " + 2 * fine + " triangles, actual " + dc.Mesh.TriangleCount);
        }

        // S3, the iso value. Promise: "inside is where the field is greater than IsoValue; set InsideIsLess for SDFs": |p| - 1 at 0.3 is the sphere of
        // radius 1.3.
        [Fact]
        public void DualContouring_Generate_SecondCallWithAnotherIsoValueIsNotItsLevelSet()
        {
            var dc = new DualContouring() {
                Implicit = new Fn() { F = p => p.Length - 1 }, InsideIsLess = true, Bounds = Cube(1.67), CellSize = 0.1, Simplify = false
            };
            dc.Generate();
            dc.IsoValue = 0.3;
            dc.Generate();
            double min = double.MaxValue, max = 0;
            foreach (int v in dc.Mesh.VertexIndices()) {
                double r = dc.Mesh.GetVertex(v).Length;
                min = Math.Min(min, r); max = Math.Max(max, r);
            }
            Assert.True(min > 1.27 && max < 1.33, "expected all vertices at radius 1.3 (+- 0.03), actual " + min + " .. " + max);
        }

        // S4. Promise (HiddenEdges): "the hidden gap / wall edges of the last FindCrossings (end points as passed to HiddenGapF / HiddenWallF)". All
        // nodes inside and a gap on every edge: the 12 edges of the one cell, 2 long at the cell size 2.
        [Fact]
        public void DualContouring_FindCrossings_HiddenEdgesOfAnotherCellSizeAreTheOldOnes()
        {
            var dc = new DualContouring() {
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(4, 4, 4)), CellSize = 1, CandidateCells = new[] { new Vector3i(1, 1, 1) },
                NodeValueF = n => 1.0, HiddenGapF = (a, b) => true
            };
            dc.FindCrossings();
            Assert.Equal(12, dc.HiddenGapEdges);
            dc.CellSize = 2;
            dc.FindCrossings();
            Assert.Equal(12, dc.HiddenEdges.Count);
            foreach (DualContouring.HiddenEdge e in dc.HiddenEdges)
                Assert.True(Math.Abs(e.A.Distance(e.B) - 2) < 1e-12, "expected edges of length 2, actual " + e.A + " to " + e.B);
        }

        // S5. Promise: "Cell (i,j,k) spans Bounds.Min + CellSize * [i,i+1] x [j,j+1] x [k,k+1]" and "if CandidateCells is set, only those cells (and the
        // cells around their sign-changing edges) are contoured": a ball at the coordinate 1,100,000 on a grid of 1 from the origin.
        [Fact]
        public void DualContouring_Generate_SparseCellsBeyondTheKeyRangeGiveAnOpenMesh()
        {
            foreach (int far in new[] { 1000, 1100000 }) {
                var c = new Vector3d(far + 0.3, 5.1, 5.2);
                var cells = new List<Vector3i>();
                for (int x = far - 6; x <= far + 6; ++x) for (int y = 0; y <= 10; ++y) for (int z = 0; z <= 10; ++z) cells.Add(new Vector3i(x, y, z));
                var dc = new DualContouring() {
                    Implicit = new Fn() { F = p => p.Distance(c) - 3.2 }, InsideIsLess = true, CellSize = 1, ParallelCompute = false,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(far + 10, 12, 12)),
                    CandidateCells = cells, NodeValueF = n => new Vector3d(n.x, n.y, n.z).Distance(c) - 3.2
                };
                dc.Generate();
                double volume = MeshMeasurements.VolumeArea(dc.Mesh, dc.Mesh.TriangleIndices(), v => dc.Mesh.GetVertex(v) - c).x;
                double exact = 4.0 / 3 * Math.PI * 3.2 * 3.2 * 3.2;
                Assert.True(dc.Mesh.IsClosed() && Math.Abs(volume - exact) < 0.15 * exact, "ball at x = " + far + ": expected a closed mesh of volume "
                    + exact + ", actual closed " + dc.Mesh.IsClosed() + ", volume " + volume + ", " + dc.Mesh.TriangleCount + " triangles");
            }
        }

        // S6. Promise: "inside is where the field is greater than IsoValue; set InsideIsLess for SDFs", and "The polygon normal must point from inside
        // to outside". Inside below the plane z = height: every triangle faces up, whatever the height.
        [Fact]
        public void DualContouring_Generate_OpenSurfaceBelowTheCentreIsTurnedOver()
        {
            foreach (double height in new[] { 0.7, 0.3 }) {
                var dc = new DualContouring() {
                    Implicit = new Fn() { F = p => p.z - height }, InsideIsLess = true, CellSize = 0.25, Simplify = false,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
                };
                dc.Generate();
                Assert.True(dc.Mesh.TriangleCount > 0);
                foreach (int t in dc.Mesh.TriangleIndices())
                    Assert.True(dc.Mesh.GetTriNormal(t).z > 0.99, "plane z = " + height + ": expected the normal (0, 0, 1), actual " + dc.Mesh.GetTriNormal(t));
            }
        }

        // S7. Promise (CoveredTriangles): "Triangles of the last Generate() that lie, by construction, inside the envelope of their grid edge": never
        // more than the mesh has. All options at their defaults.
        [Fact]
        public void DualContouring_CoveredTriangles_CountsTrianglesThatAreNotInTheMesh()
        {
            var dc = new DualContouring() {
                Implicit = new Fn() { F = p => MaxNorm(p) - 0.97 }, InsideIsLess = true, CellSize = 0.1, Bounds = Cube(1.55)
            };
            dc.Generate();
            Assert.True(dc.CoveredTriangles <= dc.Mesh.TriangleCount, "expected at most " + dc.Mesh.TriangleCount + " (the triangles of the mesh), actual "
                + dc.CoveredTriangles);
        }

        // S8. A cancelled Generate has no result: with the default Simplify = true it leaves Mesh null (AdaptiveDualContouring.Generate), and the
        // callers in the library read null as "cancelled" (MeshWindingNumberSolidify: "return null;    // cancelled").
        [Fact]
        public void DualContouring_Generate_CancelledRunKeepsTheMeshOfTheRunBefore()
        {
            foreach (bool simplify in new[] { true, false }) {
                var dc = new DualContouring() {
                    Implicit = new Fn() { F = p => p.Length - 1 }, InsideIsLess = true, CellSize = 0.25, Bounds = Cube(1.4), Simplify = simplify
                };
                dc.Generate();
                Assert.NotNull(dc.Mesh);
                dc.CancelF = () => true;
                dc.Generate();
                Assert.True(dc.Mesh == null, "Simplify = " + simplify + ": expected no mesh after a cancelled run, actual the old one with "
                    + (dc.Mesh == null ? 0 : dc.Mesh.TriangleCount) + " triangles");
            }
        }
    }
}
