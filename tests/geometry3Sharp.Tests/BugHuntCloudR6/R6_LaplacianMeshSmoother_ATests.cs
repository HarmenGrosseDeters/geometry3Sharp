using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    /// <summary> bug hunt round 6, LaplacianMeshSmoother.cs, reader A (reasons and numbers: NOTES.md) </summary>
    public class R6_LaplacianMeshSmoother_ATests
    {
        // flat plate [0,nx-1] x [0,ny-1] with unit spacing and height f(x,y); vertex id = y * nx + x
        static DMesh3 Plate(int nx, int ny, Func<int, int, double> f)
        {
            DMesh3 m = new DMesh3(false);
            for (int y = 0; y < ny; ++y)
                for (int x = 0; x < nx; ++x)
                    m.AppendVertex(new Vector3d(x, y, f(x, y)));
            for (int y = 0; y + 1 < ny; ++y) {
                for (int x = 0; x + 1 < nx; ++x) {
                    int a = y * nx + x, b = a + 1, c = a + nx + 1, d = a + nx;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        // the triangles whose three corners all pass the test
        static List<int> TrianglesWhere(DMesh3 m, Func<Vector3d, bool> inside)
        {
            List<int> tris = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                if (inside(m.GetVertex(t.a)) && inside(m.GetVertex(t.b)) && inside(m.GetVertex(t.c)))
                    tris.Add(tid);
            }
            return tris;
        }

        static bool SolveSymmetricBumps(double second, out DMesh3 mesh)
        {
            const int n = 24;
            mesh = Plate(n, n, (x, y) => (x == 5 && y == 5) ? 1.0 : (x == 18 && y == 18) ? second : 0.0);
            LaplacianMeshSmoother smoother = new LaplacianMeshSmoother(mesh);
            foreach (int vid in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(vid))
                    smoother.SetConstraint(vid, mesh.GetVertex(vid), 10, true);
            return smoother.SolveAndUpdateMesh();
        }

        // Promise (class comment): x minimizes |L x|^2 + sum (w_i |x_i - p_i|)^2; "false if the conjugate-gradient solve does not
        // converge". The boundary of the 24 x 24 plate is held at z = 0, so z = 0 everywhere has energy 0 and is the only minimum.
        // The bumps are +1 and -1, so the bounds center has z = 0 as well and the right-hand side of z is exactly 0: the stop test
        // "residual <= 1e-8 * |b|" becomes "residual <= 0". CG reaches z = 0 to 2e-15, runs on through all 1024 steps and reports a
        // failure; the bumps stay. With bumps +1 and -0.5 (center z = 0.25) the same plate is solved in about 130 steps.
        [Fact]
        public void SymmetricBumpsOnPlate_ZeroRightHandSide_SolvedButReportedAsFailure()
        {
            DMesh3 other;
            Assert.True(SolveSymmetricBumps(-0.5, out other), "premise: the plate with the bumps +1 and -0.5 is solved");
            DMesh3 mesh;
            bool ok = SolveSymmetricBumps(-1.0, out mesh);
            double max = 0;
            foreach (int vid in mesh.VertexIndices())
                max = Math.Max(max, Math.Abs(mesh.GetVertex(vid).z));
            Assert.True(ok && max < 1e-3, "bumps +1 and -1: solve returned " + ok + ", largest |z| " + max + ", expected true and 0");
        }

        // Promise: SetConstraint: "pull vertex vID towards targetPos"; Initialize: "call again if the mesh changed". Fan in z = 0
        // with free center 0 and rim 1..6 held at z = 0; vertex 7 at z = 10 is held too, then its triangle is removed (and with it
        // the vertex). All constraints of living vertices have z = 0, so z = 0 is the only minimum. The code looks up the removed id
        // in ToIndex, finds the default 0 and pulls vertex 0 to z = 10 (it ends at about 9.56), with success.
        [Fact]
        public void ConstraintOfRemovedVertex_PullsVertexZero()
        {
            DMesh3 mesh = new DMesh3(false);
            mesh.AppendVertex(Vector3d.Zero);
            for (int k = 0; k < 6; ++k)
                mesh.AppendVertex(new Vector3d(Math.Cos(k * Math.PI / 3), Math.Sin(k * Math.PI / 3), 0));
            int top = mesh.AppendVertex(new Vector3d(2, 0, 10));
            for (int k = 0; k < 6; ++k)
                mesh.AppendTriangle(0, 1 + k, 1 + (k + 1) % 6);
            int fin = mesh.AppendTriangle(2, 1, top);
            Assert.True(fin >= 0, "premise: the fin triangle was added");

            LaplacianMeshSmoother smoother = new LaplacianMeshSmoother(mesh);
            for (int vid = 1; vid <= 7; ++vid)
                smoother.SetConstraint(vid, mesh.GetVertex(vid), 10);
            smoother.Initialize();

            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(fin, true, false));
            Assert.False(mesh.IsVertex(top), "premise: vertex 7 is gone");
            Assert.False(smoother.IsConstrained(0), "premise: nobody constrained vertex 0");
            smoother.Initialize();
            Assert.True(smoother.SolveAndUpdateMesh(), "premise: the solve succeeds");
            double z = mesh.GetVertex(0).z;
            Assert.True(Math.Abs(z) < 1e-3, "vertex 0 is pulled to z = " + z + ", expected 0");
        }

        // Promise (RegionSmooth): "border of subset always has soft constraint with borderWeight, but is then snapped back to original
        // vtx pos after solve"; class comment: "smooths a set of triangles with a fixed border". Region: the part x >= 2 of a flat 5 x 5
        // plate. Its border is the outline of the rectangle [2,4] x [0,4]; only the side x = 2 is held, the three sides on the open
        // mesh boundary are not, and the rectangle (area 8) shrinks onto the line x = 2 (area 0). The mesh stays valid, no error.
        [Fact]
        public void RegionSmooth_RegionAtOpenMeshBoundary_CollapsesOntoItsInnerBorder()
        {
            DMesh3 mesh = Plate(5, 5, (x, y) => 0.0);
            List<int> region = TrianglesWhere(mesh, v => v.x > 1.5);
            Assert.Equal(16, region.Count);
            LaplacianMeshSmoother.RegionSmooth(mesh, region, 0, 0, false);
            double area = 0;
            foreach (int tid in region)
                area += mesh.GetTriArea(tid);
            double moved = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d orig = new Vector3d(vid % 5, vid / 5, 0);
                if (mesh.IsBoundaryVertex(vid))
                    moved = Math.Max(moved, mesh.GetVertex(vid).Distance(orig));
            }
            Assert.True(moved < 1e-6 && Math.Abs(area - 8) < 1e-3,
                "outline moved by " + moved + " (expected 0), area of the flat region " + area + " (expected 8)");
        }

        // Promise: "RegionSmooth() smooths a set of triangles with a fixed border"; bPreserveExteriorRings: the added vertices keep their
        // positions. Cube [-1,1]^3 whose top is a pyramid with tip (0,0,3); region: the 4 pyramid triangles, 2 exterior rings (= the
        // whole cube), preserved. With the 8 corners fixed only the tip is free; minimizing |L x|^2 over its z by hand gives z = 1.779
        // (corner weight 10 instead of fixed: 1.753). The code gives the preserved vertices weight 0 in the solve, so nothing holds
        // the cube: it shrinks to its mean, z = 3/9 = 1/3; the corners are snapped back and the tip stays there, a pit below the ring
        // z = 1. (A second component with a border, a plate, is in the region too: without it no constraint has a weight, the
        // solve fails and the tip stays at 3, which is wrong as well.)
        [Fact]
        public void RegionSmooth_PreservedRings_AreNotHeldInTheSolve_TipFallsIntoTheCube()
        {
            DMesh3 mesh = new DMesh3(false);
            double[] xs = { -1, 1, 1, -1 }, ys = { -1, -1, 1, 1 };
            for (int k = 0; k < 8; ++k)
                mesh.AppendVertex(new Vector3d(xs[k % 4], ys[k % 4], k < 4 ? -1 : 1));
            int tip = mesh.AppendVertex(new Vector3d(0, 0, 3));
            int[] t = { 4,5,8, 5,6,8, 6,7,8, 7,4,8, 0,2,1, 0,3,2, 0,1,5, 0,5,4, 1,2,6, 1,6,5, 2,3,7, 2,7,6, 3,0,4, 3,4,7 };
            for (int k = 0; k < t.Length; k += 3)
                Assert.True(mesh.AppendTriangle(t[k], t[k + 1], t[k + 2]) >= 0, "premise: cube triangle added");
            Assert.True(mesh.IsClosed(), "premise: the cube is closed");
            int cubeTris = mesh.TriangleCount, cubeVerts = mesh.VertexCount;

            DMesh3 plate = Plate(8, 4, (x, y) => 0.0);
            foreach (int vid in plate.VertexIndices())
                mesh.AppendVertex(plate.GetVertex(vid) + new Vector3d(10, 0, 5));
            foreach (int tid in plate.TriangleIndices()) {
                Index3i p = plate.GetTriangle(tid);
                mesh.AppendTriangle(p.a + cubeVerts, p.b + cubeVerts, p.c + cubeVerts);
            }
            List<int> region = new List<int> { 0, 1, 2, 3 };
            MeshFaceSelection expanded = new MeshFaceSelection(mesh);
            expanded.Select(region);
            expanded.ExpandToOneRingNeighbours(2);
            Assert.Equal(cubeTris, expanded.Count);         // premise: two rings around the pyramid are the whole cube
            region.AddRange(TrianglesWhere(mesh, v => v.x > 9.5 && v.x < 12.5));
            Assert.Equal(4 + 12, region.Count);

            Vector3d[] corners = new Vector3d[8];
            for (int k = 0; k < 8; ++k) corners[k] = mesh.GetVertex(k);
            LaplacianMeshSmoother.RegionSmooth(mesh, region, 2, 2, true);
            for (int k = 0; k < 8; ++k)
                Assert.True(mesh.GetVertex(k).Distance(corners[k]) < 1e-9, "premise: the preserved corner " + k + " stays");
            Vector3d v8 = mesh.GetVertex(tip);
            Assert.True(v8.z > 1.4 && v8.z < 2.2 && Math.Abs(v8.x) < 0.01 && Math.Abs(v8.y) < 0.01,
                "tip of the pyramid is at " + v8.x + ", " + v8.y + ", " + v8.z + ", expected 0, 0, about 1.78 (ring at z = 1)");
        }

        // Promise (RegionSmooth): "interiorWeight is soft constraint added to all vertices". So every vertex has at least the weight W =
        // 100, and as the minimum has no more energy than the input p: W |z_i - p_i| <= |L p| (z axis alone). p is flat but for one
        // vertex of height 1 with 6 neighbours of valence 6: |L p|^2 = (6/sqrt(12))^2 + 6 (1/sqrt(12))^2 = 3.5, so it moves by at most
        // 0.019. The code skips the vertices of the constrained loops: the bump (second loop) has only the weight 10^(1/4) = 1.78 and
        // moves by 0.49. Without loops the same call holds it (0.0004): adding constrained loops loosens the surface.
        [Fact]
        public void RegionSmooth_InteriorWeight_IsNotAppliedToTheConstrainedLoops()
        {
            double[] move = new double[2];
            for (int k = 0; k < 2; ++k) {
                DMesh3 mesh = Plate(9, 9, (x, y) => (x == 3 && y == 4) ? 1.0 : 0.0);
                List<int> region = TrianglesWhere(mesh, v => v.x > 0.5 && v.x < 7.5 && v.y > 0.5 && v.y < 7.5);
                Assert.Equal(72, region.Count);
                LaplacianMeshSmoother.RegionSmooth(mesh, region, k == 0 ? 0 : 2, 0, false, 10.0, 100.0);
                move[k] = Math.Abs(mesh.GetVertex(4 * 9 + 3).z - 1.0);
            }
            Assert.True(move[0] < 0.03, "premise: without loops the interior weight 100 holds the bump, it moved by " + move[0]);
            Assert.True(move[1] < 0.03, "with 2 constrained loops and interior weight 100 the bump moved by " + move[1] + ", at most 0.019 is possible");
        }
    }
}
