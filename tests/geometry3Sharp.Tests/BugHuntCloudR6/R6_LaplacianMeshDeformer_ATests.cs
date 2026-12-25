using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_LaplacianMeshDeformer_ATests
    {
        // one triangle in the plane z = height
        static DMesh3 Triangle(double height)
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, height));
            mesh.AppendVertex(new Vector3d(1, 0, height));
            mesh.AppendVertex(new Vector3d(0, 1, height));
            Assert.True(mesh.AppendTriangle(0, 1, 2) >= 0, "premise: the triangle was not added");
            return mesh;
        }

        // n x n vertices with spacing 1 in the plane z = height
        static DMesh3 Grid(int n, double height)
        {
            var mesh = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    mesh.AppendVertex(new Vector3d(i, j, height));
            for (int j = 0; j + 1 < n; ++j) {
                for (int i = 0; i + 1 < n; ++i) {
                    int a = j * n + i, b = a + 1, c = a + n, d = c + 1;
                    Assert.True(mesh.AppendTriangle(a, b, d) >= 0, "premise: a grid triangle was not added");
                    Assert.True(mesh.AppendTriangle(a, d, c) >= 0, "premise: a grid triangle was not added");
                }
            }
            return mesh;
        }

        // moves the flat mesh to z = target: each vertex with weights[vid] > 0 is constrained to its own (x, y) and z = target.
        // Returns the text of what is wrong, "" if every vertex is at z = target
        static string MoveTo(DMesh3 mesh, double[] weights, double target)
        {
            var deformer = new LaplacianMeshDeformer(mesh);
            for (int vid = 0; vid < weights.Length; ++vid) {
                if (weights[vid] > 0) {
                    Vector3d v = mesh.GetVertex(vid);
                    deformer.SetConstraint(vid, new Vector3d(v.x, v.y, target), weights[vid]);
                }
            }
            if (deformer.SolveAndUpdateMesh() == false)
                return "refused (false), z of vertex 0 is still " + mesh.GetVertex(0).z;
            double worst = 0;
            foreach (int vid in mesh.VertexIndices())
                worst = Math.Max(worst, Math.Abs(mesh.GetVertex(vid).z - target));
            return (worst < 1e-3) ? "" : "largest distance from the plane is " + worst;
        }

        // Promise: the deformer solves (L^T L + W^2) x = L^T L p + W^2 c (class: "Appendix C", normal equations of the soft constraints);
        // SparseSymmetricCG.Solve: "also handles B = 0".
        // Hand calculation: the mesh is flat at z = h, so L p_z = 0 (each row of L sums to 0). All constraints ask for z = t. Then
        // x_z = t for every vertex gives L x_z = 0 and W^2 (x_z - c_z) = 0: it is the unique solution, for every set of weights
        // (at least one > 0). For t = 0 the right-hand side is exactly 0, the stop test |r| <= 1e-8 |B| asks for |r| <= 0, the
        // solver goes on after it has the answer until p.Ap underflows (alpha = r.r / 0) or the steps run out, and the solve is refused.
        // The same meshes moved to z = 0.5 are solved.
        [Fact]
        public void FlatMeshMovedToZ0_IsRefused_ButMovedToAnotherHeightIsSolved()
        {
            // height and the weights of the three vertices of a triangle
            double[][] cases = {
                new double[] { 5, 1, 5, 3 },
                new double[] { 5, 10, 0, 0.1 },
                new double[] { 5, 0.1, 1, 0 },
                new double[] { 3, 0, 0, 0.1 },
                new double[] { 2, 2, 3, 1 },
                new double[] { 100, 0, 2, 0.2 },
                new double[] { 1, 1, 1, 0.2 },
            };
            var wrong = new List<string>();
            foreach (double[] c in cases) {
                double[] weights = { c[1], c[2], c[3] };
                string name = "triangle at z=" + c[0] + ", weights " + c[1] + ", " + c[2] + ", " + c[3];
                string control = MoveTo(Triangle(c[0]), weights, 0.5);
                Assert.True(control == "", "premise: " + name + " moved to z=0.5: " + control);
                string result = MoveTo(Triangle(c[0]), weights, 0);
                if (result != "")
                    wrong.Add(name + ": " + result);
            }

            // the same with 35 x 35 vertices, the four corners held with weight 1 (z = 1 takes about 290 steps of the 1024)
            const int n = 35;
            double[] corners = new double[n * n];
            corners[0] = corners[n - 1] = corners[n * (n - 1)] = corners[n * n - 1] = 1;
            string gridControl = MoveTo(Grid(n, 5), corners, 1);
            Assert.True(gridControl == "", "premise: grid moved to z=1: " + gridControl);
            string gridResult = MoveTo(Grid(n, 5), corners, 0);
            if (gridResult != "")
                wrong.Add("35 x 35 grid at z=5: " + gridResult);

            Assert.True(wrong.Count == 0, "moved to z=0, expected success with every vertex at z=0, but: " + string.Join("; ", wrong));
        }
    }
}
