using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_LaplacianMeshSmoother_B_ConfirmedTests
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
    }
}
