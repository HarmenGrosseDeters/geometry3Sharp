using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    /// <summary> bug hunt round 6, LaplacianMeshSmoother.cs, reader A (reasons and numbers: NOTES.md) </summary>
    public class R6_LaplacianMeshSmoother_A_OpenContractTests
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
    }
}
