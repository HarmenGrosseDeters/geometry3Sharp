using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_03b_SmootherStrongConstraint
    {
        // Call chain of M5-03. LaplacianMeshSmoother.SetConstraint: "pull vertex vID towards targetPos with the given weight
        // (larger = stronger)"; Solve minimizes |L x|^2 + sum (w_i |x_i - p_i|)^2 and "returns false if it does not converge".
        // The minimum is at most the value with x_i = p_i, about 100 here, so |x_i - p_i| <= 10 / w for every constraint.
        [Theory]
        [InlineData(1e2)]
        [InlineData(1e6)]
        [InlineData(1e9)]
        public void StronglyConstrainedVertex_ReachesItsTarget(double weight)
        {
            DMesh3 mesh = new GriddedRectGenerator() { Width = 1, Height = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            var smoother = new LaplacianMeshSmoother(mesh);
            foreach (int vid in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(vid))
                    smoother.SetConstraint(vid, mesh.GetVertex(vid), weight);
            int moved = 0;
            foreach (int vid in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(vid) == false) { moved = vid; break; }
            Vector3d target = mesh.GetVertex(moved) + new Vector3d(0.1, 0.2, 0.3);
            smoother.SetConstraint(moved, target, weight);
            var result = new Vector3d[mesh.MaxVertexID];
            Assert.True(smoother.SolveMultipleCG(result));
            Assert.True(result[moved].Distance(target) <= 10 / weight + 1e-5, "distance to the target " + result[moved].Distance(target));
        }
    }
}
