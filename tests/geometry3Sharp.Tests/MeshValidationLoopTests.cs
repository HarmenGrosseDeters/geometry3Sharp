using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R55 (MeshValidation.IsBoundaryLoop and IsEdgeLoop).
    /// </summary>
    public class MeshValidationLoopTests
    {
        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

        [Fact]
        public void IsBoundaryLoop_InvalidVertexId_ReturnsNotAVertexWithoutThrowing()
        {
            DMesh3 mesh = Grid(3);
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { -1, 0, 1 }, new int[3], false)));
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { 0, 1, mesh.MaxVertexID + 5 }, new int[3], false)));

            // Deleted vertex id also returns NotAVertex
            int removed = mesh.VertexIndices().First(v => !mesh.IsBoundaryVertex(v));
            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(removed, true, false));
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { 0, removed, 1 }, new int[3], false)));
        }

        [Fact]
        public void ShortAndRepeatedVertexLoops_RejectedByBothIsEdgeLoopAndIsBoundaryLoop()
        {
            DMesh3 mesh = Grid(3);
            EdgeLoop bdry = new MeshBoundaryLoops(mesh)[0];
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, bdry));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(mesh, bdry));

            // 1. Boundary loop listed twice (kills dropping duplicate-vertex check in both methods).
            int[] twiceV = bdry.Vertices.Concat(bdry.Vertices).ToArray();
            int[] twiceE = bdry.Edges.Concat(bdry.Edges).ToArray();
            var doubled = new EdgeLoop(mesh, twiceV, twiceE, false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, doubled));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, doubled));

            // 2. Two-vertex back-and-forth edge loop (kills dropping N < 3 in both methods).
            int bdryEid = bdry.Edges[0];
            Index2i bev = mesh.GetOrientedBoundaryEdgeV(bdryEid);
            var twoV = new EdgeLoop(mesh, new[] { bev.a, bev.b }, new[] { bdryEid, bdryEid }, false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, twoV));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, twoV));

            // 3. Empty and single-vertex loops also rejected.
            var empty = new EdgeLoop(mesh, Array.Empty<int>(), Array.Empty<int>(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, empty));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, empty));

            var single = new EdgeLoop(mesh, new[] { bev.a }, Array.Empty<int>(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, single));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, single));

            // 4. Existing error statuses still returned for valid-length simple loops.
            var reversed = new EdgeLoop(mesh, bdry.Vertices.Reverse().ToArray(), bdry.Edges.Reverse().ToArray(), false);
            Assert.Equal(ValidationStatus.IncorrectLoopOrientation, MeshValidation.IsBoundaryLoop(mesh, reversed));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, reversed));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_LoopValidationStatusesUnchanged(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Invariance.Transformed(Grid(3), s);
            EdgeLoop bdry = new MeshBoundaryLoops(mesh)[0];

            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(mesh, bdry));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, bdry));

            var doubled = new EdgeLoop(mesh, bdry.Vertices.Concat(bdry.Vertices).ToArray(), bdry.Edges.Concat(bdry.Edges).ToArray(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, doubled));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, doubled));

            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { -1, 0, 1 }, new int[3], false)));
        }
    }
}
