using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_LaplacianMeshSmoother_BTests
    {
        /// <summary> sheet of nx * ny unit cells in z = 0, vertex (i, j) has the id j * (nx + 1) + i </summary>
        static DMesh3 Sheet(int nx, int ny)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            }
            return mesh;
        }

        static double MaxAbsZ(DMesh3 mesh)
        {
            double max = 0;
            foreach (int vid in mesh.VertexIndices())
                max = Math.Max(max, Math.Abs(mesh.GetVertex(vid).z));
            return max;
        }

        // Promise: Initialize() "call again if the mesh changed"; SetConstraint(vID) pulls "vertex vID" towards its target.
        // The middle vertex 24 is pulled up to z = 10, then deleted, and Initialize() is called again. All constraints of
        // living vertices have z = 0 and the mesh is flat, so z = 0 has energy 0: it is the exact solution. The code maps
        // the deleted id to row 0 (ToIndex[24] is left at 0) and vertex 0 goes to about (2.96, 2.96, 9.86).
        [Fact]
        public void ConstraintOfDeletedVertex_IsAppliedToVertexZero()
        {
            DMesh3 mesh = Sheet(6, 6);
            var smoother = new LaplacianMeshSmoother(mesh);
            foreach (int vid in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(vid))
                    smoother.SetConstraint(vid, mesh.GetVertex(vid), 10);
            smoother.SetConstraint(24, new Vector3d(3, 3, 10), 10);
            smoother.Initialize();

            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(24));
            Assert.False(mesh.IsVertex(24), "premise: vertex 24 is deleted");
            Assert.Equal(48, mesh.VertexCount);
            smoother.Initialize();      // as documented after a change of the mesh
            Assert.True(smoother.SolveAndUpdateMesh(), "premise: the solve succeeds");

            Vector3d v0 = mesh.GetVertex(0);
            Assert.True(MaxAbsZ(mesh) < 0.01,
                "all living constraints have z = 0, but max |z| = " + MaxAbsZ(mesh) + ", vertex 0 is at " + v0);
        }

        // Promise (RegionSmooth): "if bPreserveExteriorRings, the added vertices are snapped back to their original positions".
        // Vertex 35 = (8, 3) lies on the open edge of the sheet and belongs to the region itself (it is not added). All other
        // vertices, so all constrained ones, have z = 0: the exact solution has z = 0 everywhere. The code also snaps back
        // the open mesh boundary of the region (SelectBoundaryTriEdges selects mesh boundary edges, too): z stays 1.
        [Fact]
        public void RegionSmooth_PreserveExteriorRings_LeavesOpenBoundaryOfRegionUnsmoothed()
        {
            double[] z = new double[3];
            for (int run = 0; run < 3; ++run) {
                DMesh3 mesh = Sheet(8, 6);
                mesh.SetVertex(35, new Vector3d(8, 3, 1));
                Assert.True(mesh.IsBoundaryVertex(35), "premise: vertex 35 is on the open boundary");
                var region = new List<int>();
                foreach (int tid in mesh.TriangleIndices())
                    if (mesh.GetTriCentroid(tid).x > 4)
                        region.Add(tid);
                Assert.Equal(48, region.Count);
                if (run == 0)
                    LaplacianMeshSmoother.RegionSmooth(mesh, region, 1, 0, false);
                else
                    LaplacianMeshSmoother.RegionSmooth(mesh, region, 1, 1, run == 2);
                z[run] = mesh.GetVertex(35).z;
            }
            Assert.True(Math.Abs(z[0]) < 0.01, "premise: smoothed without exterior rings, z = " + z[0]);
            Assert.True(Math.Abs(z[1]) < 0.01, "premise: smoothed with one ring that is not preserved, z = " + z[1]);
            Assert.True(Math.Abs(z[2]) < 0.01,
                "vertex 35 is part of the region, not of the added ring, and must be smoothed to z = 0, but z = " + z[2]);
        }

        /// <summary> 24 x 24 sheet, interior alternately at z = up and z = -down, rim at z = 0 and constrained there </summary>
        static bool SmoothRipple(double up, double down, out double maxAbsZ)
        {
            const int n = 24;
            DMesh3 mesh = Sheet(n, n);
            var smoother = new LaplacianMeshSmoother(mesh);
            for (int j = 0; j <= n; ++j) {
                for (int i = 0; i <= n; ++i) {
                    int vid = j * (n + 1) + i;
                    if (i == 0 || j == 0 || i == n || j == n)
                        smoother.SetConstraint(vid, mesh.GetVertex(vid), 10);
                    else
                        mesh.SetVertex(vid, new Vector3d(i, j, (i + j) % 2 == 0 ? up : -down));
                }
            }
            bool ok = smoother.SolveAndUpdateMesh();
            maxAbsZ = MaxAbsZ(mesh);
            return ok;
        }

        // Promise: false only "if the conjugate-gradient solve does not converge". The rim is held at z = 0, so z = 0 (energy 0)
        // is the exact solution. With ripples of +0.5 / -0.5 the center of the bounds has z = 0, the right-hand side of z is
        // exactly 0 and the stop test asks for a residual <= 1e-8 * 0: the iteration is at |z| = 1e-14 after about 200 steps,
        // runs on to the limit of 1024, and a solved system is reported as failed. With +0.5 / -0.4 it succeeds.
        [Fact]
        public void ConstraintsInMidPlaneOfBounds_SolvedSystemReportedAsNotConverged()
        {
            double z;
            Assert.True(SmoothRipple(0.5, 0.4, out z), "premise: the unsymmetric ripple is solved");
            Assert.True(z < 0.01, "premise: the unsymmetric ripple is flattened, max |z| = " + z);

            bool ok = SmoothRipple(0.5, 0.5, out z);
            Assert.True(ok && z < 0.01, "the symmetric ripple must be flattened too: returned " + ok + ", max |z| = " + z);
        }
    }
}
