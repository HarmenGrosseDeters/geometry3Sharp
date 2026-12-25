using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    /// <summary> bug hunt round 6, LaplacianMeshSmoother.cs, reader A (reasons and numbers: NOTES.md) </summary>
    public class R6_LaplacianMeshSmoother_A_ConfirmedTests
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
