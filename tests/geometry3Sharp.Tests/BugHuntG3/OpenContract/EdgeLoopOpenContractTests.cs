using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class EdgeLoopOpenContractTests
    {
        private static DMesh3 MakeUnitQuadMesh()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        // Suspicion 8: CorrectOrientation() and FromVertices(..., bAutoOrient: true) inspect only
        // edge (Vertices[0], Vertices[1]). On a valid non-boundary loop that shares some edges with the
        // mesh boundary and some with the interior, whether the loop is reversed depends on cyclic start vertex.
        [Fact]
        public void CorrectOrientation_And_FromVerticesAutoOrient_NonBoundaryMixedLoopDependsOnStartVertex()
        {
            DMesh3 mesh = MakeUnitQuadMesh();

            // Loop around triangle (0,1,2) in reverse order: edges (2,1) and (1,0) are boundary, edge (0,2) is internal.
            // Because edge (0,2) is internal, this is NOT a border edge-loop (IsBoundaryLoop() == false).
            EdgeLoop rotStartsAtBoundary = EdgeLoop.FromVertices(mesh, new int[] { 2, 1, 0 });
            EdgeLoop rotStartsAtInternal = EdgeLoop.FromVertices(mesh, new int[] { 0, 2, 1 });

            Assert.False(rotStartsAtBoundary.IsBoundaryLoop());
            Assert.False(rotStartsAtInternal.IsBoundaryLoop());

            bool reversedWhenBoundaryFirst = rotStartsAtBoundary.CorrectOrientation();
            bool reversedWhenInternalFirst = rotStartsAtInternal.CorrectOrientation();

            EdgeLoop autoBoundaryFirst = EdgeLoop.FromVertices(mesh, new int[] { 2, 1, 0 }, true);
            EdgeLoop autoInternalFirst = EdgeLoop.FromVertices(mesh, new int[] { 0, 2, 1 }, true);

            // Both inputs represent the exact same cyclic non-boundary loop; behavior should be cyclic-invariant
            // (and per doc "if this is a border edge-loop", neither should reverse a non-border loop).
            Assert.True(
                !reversedWhenBoundaryFirst && !reversedWhenInternalFirst &&
                autoBoundaryFirst.IsSameLoop(autoInternalFirst, false),
                string.Format(
                    "Non-boundary mixed loop orientation depended on start vertex: " +
                    "CorrectOrientation(boundary-first)={0} V=[{1}], CorrectOrientation(internal-first)={2} V=[{3}]; " +
                    "FromVertices(autoOrient) boundary-first V=[{4}] vs internal-first V=[{5}].",
                    reversedWhenBoundaryFirst, string.Join(",", rotStartsAtBoundary.Vertices),
                    reversedWhenInternalFirst, string.Join(",", rotStartsAtInternal.Vertices),
                    string.Join(",", autoBoundaryFirst.Vertices),
                    string.Join(",", autoInternalFirst.Vertices)));
        }
    }
}
