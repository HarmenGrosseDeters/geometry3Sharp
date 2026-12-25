using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_LaplacianMeshDeformer_B_OpenContractTests
    {
        // 2 x 2 quads of side 1 in the plane z = 0, all with the diagonal (i,j)-(i+1,j+1). Vertex 4 is the only interior
        // vertex; its neighbours are 0, 1, 3, 5, 7, 8 with 3, 4, 4, 4, 4, 3 edges
        static DMesh3 Grid2x2()
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= 2; ++j)
                for (int i = 0; i <= 2; ++i)
                    mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 2; ++i) {
                    int a = j * 3 + i, b = a + 1, c = a + 3, d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            return mesh;
        }

        // Promise, docs/guides/remeshing-and-deformation.md, "Handle-Based Deformation": LaplacianMeshDeformer is a "Basic
        // uniform-weight Laplacian deformation". With UseSoftConstraintNormalEquations = false the system is
        // (L + W) x = L p + W c; the row of the free vertex 4 (no W) says: sum over its neighbours of w_j (u_4 - u_j) = 0 for the
        // displacements u = x - p. With uniform weights (w_j = 1, and also w_j = 1/n) this is
        //     u_4 = (u_0 + u_1 + u_3 + u_5 + u_7 + u_8) / 6, whatever the neighbours' own displacements are.
        // The corners 0 and 8 are pulled to z = 1, the other border vertices to z = 0, all with weight 1:
        // the uniform system gives u_4 = 2/7 = 0.285714 (= the mean). The code uses w_j = 1/sqrt(n_4 + n_j) (1/3 for 0 and 8,
        // 1/sqrt(10) for the others) and returns u_4 = 0.313188, where the mean of its neighbours is 0.308210.
        [Fact]
        public void UniformWeightDeformation_FreeVertexIsNotTheMeanOfItsNeighbours()
        {
            DMesh3 mesh = Grid2x2();
            Assert.Equal(9, mesh.VertexCount);
            Assert.Equal(8, mesh.TriangleCount);
            Assert.Equal(6, mesh.GetVtxEdgeCount(4));
            Assert.False(mesh.IsBoundaryVertex(4));

            var deformer = new LaplacianMeshDeformer(mesh);
            deformer.UseSoftConstraintNormalEquations = false;
            foreach (int vid in new int[] { 0, 1, 2, 3, 5, 6, 7, 8 }) {
                Vector3d p = mesh.GetVertex(vid);
                double z = (vid == 0 || vid == 8) ? 1.0 : 0.0;
                deformer.SetConstraint(vid, new Vector3d(p.x, p.y, z), 1.0);
            }
            Assert.False(deformer.IsConstrained(4));

            var result = new Vector3d[mesh.MaxVertexID];
            Assert.True(deformer.Solve(result), "premise: the solve reports success");
            Assert.True(result[0].z > 0.5 && result[8].z > 0.5, "premise: the handles moved, z = " + result[0].z + " and " + result[8].z);

            double sum = 0;
            int count = 0;
            foreach (int nbr in mesh.VtxVerticesItr(4)) {
                sum += result[nbr].z;
                count++;
            }
            Assert.Equal(6, count);
            double mean = sum / count;
            Assert.True(Math.Abs(result[4].z - mean) < 1e-4,
                "uniform weights: the free vertex must be the mean of its neighbours, " + mean + ", but it is at z = " + result[4].z);
        }
    }
}
